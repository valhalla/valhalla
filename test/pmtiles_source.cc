#include "midgard/constants.h"
#include "pmtiles_writer.h"
#include "skadi/sample.h"
#include "src/skadi/pmtiles_source.h"

#include <boost/property_tree/ptree.hpp>
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <random>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace valhalla;
using namespace valhalla::skadi;
using valhalla::midgard::PointLL;

namespace {

std::unique_ptr<byte_reader> memory(const std::string& archive) {
  return std::make_unique<test::memory_reader>(archive);
}

} // namespace

TEST(PmtilesSource, RejectsBadArchives) {
  const std::string good = test::write_pmtiles({{{12, 1, 1}, "x"}});
  ASSERT_NO_THROW(pmtiles_source(memory(good)));
  const auto patched = [&good](size_t at, char value) {
    std::string bad = good;
    bad[at] = value;
    return bad;
  };
  const std::vector<std::string> archives = {
      std::string(300, 'x'),
      patched(0, 'X'),
      patched(7, 2),
      patched(7, 4),
      patched(16, char(good[16] - 1)), // root directory length
      patched(97, char(pmtiles_compression::kBrotli)),
      patched(98, char(pmtiles_compression::kGzip)),
      patched(99, char(pmtiles_tile_type::kPng)),
      patched(101, 40),
      good.substr(0, 100),
      good.substr(0, good.size() - 1),
  };
  for (size_t i = 0; i < archives.size(); ++i) {
    EXPECT_THROW(pmtiles_source(memory(archives[i])), std::runtime_error) << i;
  }
}

namespace {

constexpr double kMaxMercatorLat = 85.0511287798066;

// global pixel of a point and the lon/lat of a global pixel, written independently of mercator.h
std::pair<double, double> to_pixel(double lon, double lat, uint8_t z) {
  const double world = 512.0 * std::ldexp(1.0, z);
  const double phi = lat * midgard::kRadPerDegD;
  return {(lon + 180.0) / 360.0 * world,
          (1.0 - std::asinh(std::tan(phi)) / midgard::kPiD) / 2.0 * world};
}

PointLL to_lonlat(double gx, double gy, uint8_t z) {
  const double world = 512.0 * std::ldexp(1.0, z);
  const double lon = gx / world * 360.0 - 180.0;
  const double lat =
      std::atan(std::sinh(midgard::kPiD * (1.0 - 2.0 * gy / world))) * midgard::kDegPerRadD;
  return {lon, lat};
}

// Heights distinct per zoom and tile, so the chosen zoom shows in the value; px / 256 gives every
// Terrarium blue value, all exact in float32
double height(const tile_key& k, uint32_t px, uint32_t py) {
  return 1000.0 * (k.z - 11) + 13.0 * (k.x % 8) + 29.0 * (k.y % 8) + px / 256.0 + 0.5 * py;
}

struct fixture_tile {
  tile_key key;
  bool all_void = false;
};

// Tiles present by packed key; the oracle reads heights from `height`, NaN for void tiles.
struct layout {
  std::map<uint64_t, fixture_tile> tiles;
  uint8_t min_zoom = 255;
  uint8_t max_zoom = 0;

  void add(const tile_key& k, bool all_void = false) {
    tiles[k.pack()] = {k, all_void};
    min_zoom = std::min(min_zoom, k.z);
    max_zoom = std::max(max_zoom, k.z);
  }
  const fixture_tile* find(const tile_key& k) const {
    auto it = tiles.find(k.pack());
    return it == tiles.end() ? nullptr : &it->second;
  }
};

// Independent zoom choice: the highest zoom whose 4 corner tiles exist; voids are renormalised.
double oracle(const layout& l, double lon, double lat, int* zoom = nullptr) {
  if (zoom) {
    *zoom = -1;
  }
  for (int z = l.max_zoom; z >= l.min_zoom; --z) {
    const auto [x, y] = to_pixel(lon, lat, uint8_t(z));
    const int64_t world = int64_t(512) << z;
    const double fx = x - 0.5, fy = y - 0.5;
    const double i = std::floor(fx), j = std::floor(fy);
    const double u = fx - i, v = fy - j;
    const double w[4] = {(1 - u) * (1 - v), u * (1 - v), (1 - u) * v, u * v};
    double sum = 0, weight = 0;
    bool all = true;
    for (int c = 0; c < 4 && all; ++c) {
      const int64_t gx = ((int64_t(i) + (c & 1)) % world + world) % world;
      const int64_t gy = std::clamp<int64_t>(int64_t(j) + (c >> 1), 0, world - 1);
      const tile_key k{uint8_t(z), uint32_t(gx / 512), uint32_t(gy / 512)};
      const fixture_tile* t = l.find(k);
      if (!t) {
        all = false;
      } else if (!t->all_void) {
        sum += w[c] * height(k, uint32_t(gx % 512), uint32_t(gy % 512));
        weight += w[c];
      }
    }
    if (all) {
      if (zoom) {
        *zoom = z;
      }
      return weight == 0 ? kNoDataValue : sum / weight;
    }
  }
  return kNoDataValue;
}

std::string encode_tile(const fixture_tile& t) {
  return test::terrarium_webp([&](uint32_t px, uint32_t py) {
    return t.all_void ? std::numeric_limits<double>::quiet_NaN() : height(t.key, px, py);
  });
}

// 3x3 z12 tiles around 8.5 E 47 N, bottom right one void; z13 under the left two columns, so the
// z13 coverage edge runs between columns cx and cx + 1. Plus two z12 tiles across 180 E.
struct world {
  layout l;
  tile_key centre;
  uint32_t antimeridian_row;
  std::string archive;
  std::string leafy;
  double min_lon, max_lon, min_lat, max_lat;
};

const world& fixture() {
  static const world w = [] {
    world w;
    const auto [x, y] = to_pixel(8.5, 47.0, 12);
    w.centre = {12, uint32_t(x / 512), uint32_t(y / 512)};
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        const tile_key k{12, w.centre.x + dx, w.centre.y + dy};
        w.l.add(k, dx == 1 && dy == 1);
        if (dx <= 0) {
          for (uint32_t c = 0; c < 4; ++c) {
            w.l.add({13, 2 * k.x + (c & 1), 2 * k.y + (c >> 1)});
          }
        }
      }
    }
    w.antimeridian_row = uint32_t(to_pixel(179.99, -17.0, 12).second / 512);
    w.l.add({12, 0, w.antimeridian_row});
    w.l.add({12, 4095, w.antimeridian_row});

    std::vector<test::pmtiles_tile> tiles;
    for (const auto& [packed, t] : w.l.tiles) {
      tiles.push_back({t.key, encode_tile(t)});
    }
    w.archive = test::write_pmtiles(tiles);
    test::pmtiles_writer_options leafy;
    leafy.leaf_entries = 4;
    leafy.internal_compression = pmtiles_compression::kGzip;
    w.leafy = test::write_pmtiles(tiles, leafy);

    const PointLL nw = to_lonlat(512.0 * (w.centre.x - 1), 512.0 * (w.centre.y - 1), 12);
    const PointLL se = to_lonlat(512.0 * (w.centre.x + 2), 512.0 * (w.centre.y + 2), 12);
    w.min_lon = nw.lng();
    w.max_lon = se.lng();
    w.min_lat = se.lat();
    w.max_lat = nw.lat();
    return w;
  }();
  return w;
}

// Uniform points over the 3x3 block, widened by 10% on each side to reach outside it.
std::vector<PointLL> random_points(size_t n, uint32_t seed) {
  const world& w = fixture();
  const double dlon = (w.max_lon - w.min_lon) * 0.1, dlat = (w.max_lat - w.min_lat) * 0.1;
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> lon(w.min_lon - dlon, w.max_lon + dlon);
  std::uniform_real_distribution<double> lat(w.min_lat - dlat, w.max_lat + dlat);
  std::vector<PointLL> pts;
  for (size_t i = 0; i < n; ++i) {
    pts.emplace_back(lon(rng), lat(rng));
  }
  return pts;
}

} // namespace

// one z18 tile inside a z12 one, as in the regional archives
struct nested_tiles {
  layout all;
  layout z12_only;
  std::string archive;
  PointLL inside;
  PointLL outside;
};

const nested_tiles& nested() {
  static const nested_tiles n = [] {
    nested_tiles n;
    const auto [x12, y12] = to_pixel(8.5, 47.0, 12);
    const tile_key k12{12, uint32_t(x12 / 512), uint32_t(y12 / 512)};
    const auto [x18, y18] = to_pixel(8.5, 47.0, 18);
    n.all.add(k12);
    n.all.add({18, uint32_t(x18 / 512), uint32_t(y18 / 512)});
    n.z12_only.add(k12);
    std::vector<test::pmtiles_tile> tiles;
    for (const auto& [packed, t] : n.all.tiles) {
      tiles.push_back({t.key, encode_tile(t)});
    }
    n.archive = test::write_pmtiles(tiles);
    n.inside =
        to_lonlat(std::floor(x18 / 512) * 512 + 300.25, std::floor(y18 / 512) * 512 + 200.75, 18);
    n.outside = to_lonlat(512.0 * k12.x + 100.25, 512.0 * k12.y + 100.75, 12);
    return n;
  }();
  return n;
}

TEST(PmtilesSource, SamplesArchiveMaxZoom) {
  const nested_tiles& n = nested();
  pmtiles_source s(memory(n.archive));
  for (const PointLL& p : {n.inside, n.outside}) {
    int zoom = -1;
    const double want = oracle(n.all, p.lng(), p.lat(), &zoom);
    EXPECT_EQ(zoom, p == n.inside ? 18 : 12);
    EXPECT_NEAR(s.get(p), want, 1e-9);
  }
}

TEST(PmtilesSource, MaxZoomCapsSampledZoom) {
  const nested_tiles& n = nested();
  const double z12 = oracle(n.z12_only, n.inside.lng(), n.inside.lat());
  const double z18 = oracle(n.all, n.inside.lng(), n.inside.lat());
  ASSERT_NE(z12, z18);
  for (uint8_t cap : {12, 13, 17}) {
    pmtiles_source s(memory(n.archive), kDefaultCacheBytes, cap);
    EXPECT_NEAR(s.get(n.inside), z12, 1e-9) << cap;
  }
  pmtiles_source s(memory(n.archive), kDefaultCacheBytes, 40);
  EXPECT_NEAR(s.get(n.inside), z18, 1e-9);
  EXPECT_THROW(pmtiles_source(memory(n.archive), kDefaultCacheBytes, 11), std::runtime_error);
}

TEST(PmtilesSource, ConfigMaxZoom) {
  const nested_tiles& n = nested();
  const std::string path = "test/data/pmtiles_config_max_zoom.pmtiles";
  std::ofstream(path, std::ios::binary) << n.archive;
  const double z12 = oracle(n.z12_only, n.inside.lng(), n.inside.lat());
  const double z18 = oracle(n.all, n.inside.lng(), n.inside.lat());

  boost::property_tree::ptree config;
  config.put("additional_data.elevation", path);
  EXPECT_NEAR(skadi::sample::create(config)->get(n.inside), z12, 1e-9);
  EXPECT_NEAR(skadi::sample::create(path)->get(n.inside), z12, 1e-9);
  config.put("additional_data.elevation_max_zoom", 18);
  EXPECT_NEAR(skadi::sample::create(config)->get(n.inside), z18, 1e-9);
  EXPECT_NEAR(skadi::sample::create(path, 18)->get(n.inside), z18, 1e-9);
  // out of uint8_t range falls back to the default
  for (int bad : {-1, 300}) {
    config.put("additional_data.elevation_max_zoom", bad);
    EXPECT_NEAR(skadi::sample::create(config)->get(n.inside), z12, 1e-9) << bad;
  }
  std::filesystem::remove(path);
}

TEST(PmtilesSource, PixelCentres) {
  const world& w = fixture();
  pmtiles_source s(memory(w.archive));
  std::mt19937 rng(7);
  std::uniform_int_distribution<uint32_t> px(1, 510);
  for (const auto& [packed, t] : w.l.tiles) {
    const bool covered = t.key.z == 12 && w.l.find({13, 2 * t.key.x, 2 * t.key.y});
    if (t.all_void || covered) {
      continue;
    }
    for (int n = 0; n < 20; ++n) {
      const uint32_t x = px(rng), y = px(rng);
      const PointLL p = to_lonlat(512.0 * t.key.x + x + 0.5, 512.0 * t.key.y + y + 0.5, t.key.z);
      EXPECT_NEAR(s.get(p), height(t.key, x, y), 1e-6) << t.key.z << "/" << t.key.x;
    }
  }
}

TEST(PmtilesSource, MatchesOracle) {
  const world& w = fixture();
  pmtiles_source s(memory(w.archive));
  constexpr int kAnyZoom = -2;
  // each point with the zoom the oracle must choose, -1 for none
  std::vector<std::pair<PointLL, int>> pts;
  // corners where 4 z13 tiles meet
  for (uint32_t tx : {2 * w.centre.x - 1, 2 * w.centre.x, 2 * w.centre.x + 1}) {
    for (uint32_t ty : {2 * w.centre.y - 1, 2 * w.centre.y, 2 * w.centre.y + 1}) {
      for (double dx : {-0.5, -0.3, 0.0, 0.25, 0.49}) {
        for (double dy : {-0.45, -0.1, 0.0, 0.3, 0.5}) {
          pts.push_back({to_lonlat(512.0 * tx + dx, 512.0 * ty + dy, 13), 13});
        }
      }
    }
  }
  // a z12 corner of 4 valid tiles beyond the z13 coverage
  pts.push_back({to_lonlat(512.0 * (w.centre.x + 1) + 0.2, 512.0 * w.centre.y - 0.3, 12), 12});
  // a z13 sample needs pixel centres on both sides once within half a pixel of the z13 edge
  const double edge = 512.0 * (2 * (w.centre.x + 1));
  for (double dx : {-5.0, -0.6, -0.5001, -0.4999, -0.25, 0.0, 0.25, 3.0}) {
    pts.push_back({to_lonlat(edge + dx, 512.0 * (2 * w.centre.y) + 100.25, 13), dx < -0.5 ? 13 : 12});
  }
  const double wrap = 512.0 * 4096, row = 512.0 * w.antimeridian_row + 200.25;
  for (double gx : {wrap - 0.7, wrap - 0.5, wrap - 0.3, 0.0, 0.2, 0.5}) {
    pts.push_back({to_lonlat(gx, row, 12), 12});
  }
  for (const PointLL& p : std::vector<PointLL>{{0.0, 0.0},
                                               {w.min_lon - 1e-4, (w.min_lat + w.max_lat) / 2},
                                               {(w.min_lon + w.max_lon) / 2, w.max_lat + 1e-4}}) {
    pts.push_back({p, -1});
  }
  // inside the block but within half a z12 pixel of its border: some corner is always missing
  pts.push_back({to_lonlat(512.0 * (w.centre.x - 1) + 0.2, 512.0 * w.centre.y, 12), -1});
  const tile_key v{12, w.centre.x + 1, w.centre.y + 1};
  for (double d : {1.0, 100.5, 255.0, 510.9}) {
    pts.push_back({to_lonlat(512.0 * v.x + d, 512.0 * v.y + 300.0, 12), 12});
  }
  pts.push_back({to_lonlat(512.0 * v.x + 200.3, 512.0 * v.y - 0.1, 12), 12});
  for (const PointLL& p : random_points(20000, 3)) {
    pts.push_back({p, kAnyZoom});
  }
  std::shuffle(pts.begin(), pts.end(), std::mt19937(5));

  std::vector<PointLL> coords;
  for (const auto& [p, zoom] : pts) {
    coords.push_back(p);
  }
  const auto batch = s.get_all(coords);
  // below the grouping threshold
  const auto few = s.get_all(std::span(coords).first(7));
  for (size_t i = 0; i < pts.size(); ++i) {
    const auto& [p, expected_zoom] = pts[i];
    int zoom = 0;
    const double want = oracle(w.l, p.lng(), p.lat(), &zoom);
    if (expected_zoom != kAnyZoom) {
      ASSERT_EQ(zoom, expected_zoom) << p.lng() << "," << p.lat();
    }
    const double got = s.get(p);
    if (want == kNoDataValue) {
      ASSERT_EQ(got, kNoDataValue) << p.lng() << "," << p.lat();
    } else {
      ASSERT_NEAR(got, want, 1e-9) << p.lng() << "," << p.lat();
    }
    ASSERT_EQ(batch[i], got) << i;
    if (i < few.size()) {
      ASSERT_EQ(few[i], got) << i;
    }
  }
  EXPECT_TRUE(s.get_all({}).empty());

  // half a pixel below the void tile's top border the valid row above carries the whole weight
  const PointLL above = to_lonlat(512.0 * v.x + 200.5, 512.0 * v.y + 0.25, 12);
  EXPECT_NEAR(s.get(above), height({12, v.x, v.y - 1}, 200, 511), 1e-6);
}

TEST(PmtilesSource, NoDataOutsideMercatorRange) {
  // tiles where out-of-range points would land if they were clamped or wrapped instead
  const auto [px, py] = to_pixel(8.5, -17.0, 12);
  const uint32_t column = uint32_t(px / 512), row = uint32_t(py / 512);
  layout l;
  for (const tile_key& k :
       std::vector<tile_key>{{12, column, 0}, {12, column, 4095}, {12, 0, row}, {12, 4095, row}}) {
    l.add(k);
  }
  std::vector<test::pmtiles_tile> tiles;
  for (const auto& [packed, t] : l.tiles) {
    tiles.push_back({t.key, encode_tile(t)});
  }
  pmtiles_source s(memory(test::write_pmtiles(tiles)));

  const std::vector<PointLL> valid{{8.5, kMaxMercatorLat},
                                   {8.5, -kMaxMercatorLat},
                                   {180.0, -17.0},
                                   {-180.0, -17.0}};
  for (const PointLL& p : valid) {
    EXPECT_NE(s.get(p), kNoDataValue) << p.lng() << "," << p.lat();
  }
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<PointLL> invalid{{8.5, std::nextafter(kMaxMercatorLat, 90.0)},
                                     {8.5, std::nextafter(-kMaxMercatorLat, -90.0)},
                                     {std::nextafter(180.0, 181.0), -17.0},
                                     {std::nextafter(-180.0, -181.0), -17.0},
                                     {nan, -17.0},
                                     {8.5, nan}};
  for (const PointLL& p : invalid) {
    EXPECT_EQ(s.get(p), kNoDataValue) << p.lng() << "," << p.lat();
  }

  // big enough for get_all to group the batch by tile
  std::vector<PointLL> batch;
  for (int i = 0; i < 3; ++i) {
    batch.insert(batch.end(), valid.begin(), valid.end());
    batch.insert(batch.end(), invalid.begin(), invalid.end());
  }
  std::shuffle(batch.begin(), batch.end(), std::mt19937(11));
  const auto got = s.get_all(batch);
  for (size_t i = 0; i < batch.size(); ++i) {
    EXPECT_EQ(got[i], s.get(batch[i])) << i;
  }
}

TEST(PmtilesSource, CorruptTileThrows) {
  const world& w = fixture();
  // beyond the z13 coverage, so samples there decode it
  const tile_key corrupt{12, w.centre.x + 1, w.centre.y};
  std::vector<test::pmtiles_tile> tiles;
  for (const auto& [packed, t] : w.l.tiles) {
    tiles.push_back({t.key, t.key == corrupt ? std::string("RIFF-not-webp") : encode_tile(t)});
  }
  pmtiles_source s(memory(test::write_pmtiles(tiles)));
  const PointLL inside = to_lonlat(512.0 * corrupt.x + 100.5, 512.0 * corrupt.y + 100.5, 12);
  // thrown on every attempt, never cached as NODATA
  for (int i = 0; i < 2; ++i) {
    EXPECT_THROW(s.get(inside), std::runtime_error);
  }
  EXPECT_THROW(s.get_all(random_points(100, 13)), std::runtime_error);
  const PointLL other = to_lonlat(512.0 * corrupt.x + 100.5, 512.0 * (corrupt.y - 1) + 100.5, 12);
  EXPECT_NEAR(s.get(other), oracle(w.l, other.lng(), other.lat()), 1e-9);
}

TEST(PmtilesSource, ThreadStress) {
  const auto pts = random_points(20000, 10);
  pmtiles_source single(memory(fixture().leafy));
  const auto want = single.get_all(pts);

  // a budget of ~6 tiles keeps loads and eviction busy
  pmtiles_source s(memory(fixture().leafy), 6 * 1024 * 1024 + 8192);
  std::atomic<size_t> mismatches{0};
  std::vector<std::thread> threads;
  for (uint32_t t = 0; t < 16; ++t) {
    threads.emplace_back([&, t] {
      std::mt19937 rng(100 + t);
      std::vector<size_t> order(pts.size());
      for (size_t i = 0; i < order.size(); ++i) {
        order[i] = i;
      }
      std::shuffle(order.begin(), order.end(), rng);
      std::vector<PointLL> mine(pts.size());
      for (size_t i = 0; i < order.size(); ++i) {
        mine[i] = pts[order[i]];
      }
      std::vector<double> got(pts.size());
      std::uniform_int_distribution<size_t> batch(1, 3000);
      for (size_t i = 0; i < mine.size();) {
        const size_t n = std::min(batch(rng), mine.size() - i);
        const auto part = s.get_all({mine.data() + i, n});
        std::copy(part.begin(), part.end(), got.begin() + i);
        i += n;
      }
      for (size_t i = 0; i < order.size(); ++i) {
        if (got[i] != want[order[i]]) {
          mismatches.fetch_add(1);
        }
      }
    });
  }
  for (auto& t : threads) {
    t.join();
  }
  EXPECT_EQ(mismatches.load(), 0u);
}
