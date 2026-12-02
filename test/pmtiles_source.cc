#include "pmtiles_writer.h"
#include "skadi/sample.h"
#include "src/skadi/pmtiles_source.h"

#include <boost/property_tree/ptree.hpp>
#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <numbers>
#include <random>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace valhalla;
using namespace valhalla::skadi;
using valhalla::midgard::PointLL;
using fake_getter = ::test::fake_range_getter;
using ::test::memory_reader;
using ::test::pmtiles_tile;
using ::test::pmtiles_writer_options;
using ::test::write_pmtiles;

namespace {

constexpr size_t kBigBudget = size_t(1) << 30;

std::unique_ptr<byte_reader> memory(const std::string& archive) {
  return std::make_unique<memory_reader>(archive);
}

// An archive written to test/data for sample::create, removed again on destruction
struct temp_archive {
  explicit temp_archive(const std::string& bytes, const std::string& name = "a.pmtiles") {
    std::filesystem::create_directories(dir);
    path = dir + "/" + name;
    std::ofstream(path, std::ios::binary).write(bytes.data(), bytes.size());
  }
  ~temp_archive() {
    std::filesystem::remove_all(dir);
  }
  std::string dir = "test/data/pmtiles_source_" + std::to_string(getpid());
  std::string path;
};

boost::property_tree::ptree elevation_config(const std::string& source) {
  boost::property_tree::ptree pt;
  pt.put("additional_data.elevation", source);
  return pt;
}

} // namespace

TEST(SkadiPmtilesSource, RejectsBadArchives) {
  EXPECT_THROW(pmtiles_source(memory(std::string(300, 'x')), kBigBudget), std::runtime_error);
  pmtiles_writer_options png;
  png.tile_type = pmtiles_tile_type::kPng;
  const std::string png_archive = write_pmtiles({{{12, 1, 1}, "png"}}, png);
  EXPECT_THROW(pmtiles_source(memory(png_archive), kBigBudget), std::runtime_error);
  const std::string z12 = write_pmtiles({{{12, 1, 1}, "webp"}});
  EXPECT_THROW(pmtiles_source(memory(z12), kBigBudget, 11), std::runtime_error);
  EXPECT_NO_THROW(pmtiles_source(memory(z12), kBigBudget, 12));
}

namespace {

// a memory reader and a view of its read count; without leaves, reads after opening = decodes
std::pair<std::unique_ptr<byte_reader>, const memory_reader*> counting(const std::string& archive) {
  auto reader = std::make_unique<memory_reader>(archive);
  const memory_reader* view = reader.get();
  return {std::move(reader), view};
}

// global pixel of a point and the lon/lat of a global pixel, written independently of mercator.h
std::pair<double, double> to_pixel(double lon, double lat, uint8_t z) {
  const double world = 512.0 * std::ldexp(1.0, z);
  const double phi = lat * (std::numbers::pi / 180.0);
  return {(lon + 180.0) / 360.0 * world,
          (1.0 - std::asinh(std::tan(phi)) / std::numbers::pi) / 2.0 * world};
}

PointLL to_lonlat(double gx, double gy, uint8_t z) {
  const double world = 512.0 * std::ldexp(1.0, z);
  const double lon = gx / world * 360.0 - 180.0;
  const double lat =
      std::atan(std::sinh(std::numbers::pi * (1.0 - 2.0 * gy / world))) * 180.0 / std::numbers::pi;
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

  void add(const tile_key& k, bool all_void = false) {
    tiles[k.pack()] = {k, all_void};
  }
  const fixture_tile* find(const tile_key& k) const {
    auto it = tiles.find(k.pack());
    return it == tiles.end() ? nullptr : &it->second;
  }
};

// Independent zoom choice: the highest zoom whose 4 corner tiles exist; voids are renormalised.
double
oracle(const layout& l, double lon, double lat, uint8_t cap, uint8_t min_zoom, int* zoom = nullptr) {
  if (zoom) {
    *zoom = -1;
  }
  if (!(std::abs(lat) <= 85.0511287798066) || !(std::abs(lon) <= 360.0)) {
    return kNoDataValue;
  }
  for (int z = cap; z >= min_zoom; --z) {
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
// z13 coverage edge runs between columns cx and cx + 1
struct world {
  layout l;
  tile_key centre;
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
    std::vector<pmtiles_tile> tiles;
    for (const auto& [packed, t] : w.l.tiles) {
      tiles.push_back({t.key, encode_tile(t)});
    }
    w.archive = write_pmtiles(tiles);
    pmtiles_writer_options leafy;
    leafy.leaf_entries = 4;
    leafy.internal_compression = pmtiles_compression::kGzip;
    w.leafy = write_pmtiles(tiles, leafy);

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

// Uniform points over the fixture block, widened by 10% on each side to reach outside it.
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

void expect_oracle(pmtiles_source& s, const std::vector<PointLL>& pts, uint8_t cap) {
  const auto got = s.get_all(pts);
  for (size_t i = 0; i < pts.size(); ++i) {
    const double want = oracle(fixture().l, pts[i].lng(), pts[i].lat(), cap, 12);
    if (want == kNoDataValue) {
      ASSERT_EQ(got[i], kNoDataValue) << i << " " << pts[i].lng() << "," << pts[i].lat();
    } else {
      ASSERT_NEAR(got[i], want, 1e-9) << i << " " << pts[i].lng() << "," << pts[i].lat();
    }
  }
}

} // namespace

TEST(SkadiPmtilesSource, CapAndZooms) {
  pmtiles_source s13(memory(fixture().archive), kBigBudget);
  EXPECT_EQ(s13.max_zoom(), 13);
  EXPECT_EQ(s13.min_zoom(), 12);
  pmtiles_source s12(memory(fixture().archive), kBigBudget, 12);
  EXPECT_EQ(s12.max_zoom(), 12);
}

TEST(SkadiPmtilesSource, SamplesArchiveMaxZoom) {
  // one z18 tile inside a z12 one, as in the regional archives
  layout l;
  const auto [x12, y12] = to_pixel(8.5, 47.0, 12);
  const tile_key k12{12, uint32_t(x12 / 512), uint32_t(y12 / 512)};
  const auto [x18, y18] = to_pixel(8.5, 47.0, 18);
  l.add(k12);
  l.add({18, uint32_t(x18 / 512), uint32_t(y18 / 512)});
  std::vector<pmtiles_tile> tiles;
  for (const auto& [packed, t] : l.tiles) {
    tiles.push_back({t.key, encode_tile(t)});
  }
  pmtiles_source s(memory(write_pmtiles(tiles)), kBigBudget);
  EXPECT_EQ(s.max_zoom(), 18);
  const PointLL inside =
      to_lonlat(std::floor(x18 / 512) * 512 + 300.25, std::floor(y18 / 512) * 512 + 200.75, 18);
  const PointLL outside = to_lonlat(512.0 * k12.x + 100.25, 512.0 * k12.y + 100.75, 12);
  for (const PointLL& p : {inside, outside}) {
    int zoom = -1;
    const double want = oracle(l, p.lng(), p.lat(), 18, 12, &zoom);
    EXPECT_EQ(zoom, p == inside ? 18 : 12);
    EXPECT_NEAR(s.get(p), want, 1e-9);
  }
}

TEST(SkadiPmtilesSource, PixelCentres) {
  const world& w = fixture();
  pmtiles_source s13(memory(w.archive), kBigBudget);
  pmtiles_source s12(memory(w.archive), kBigBudget, 12);
  std::mt19937 rng(7);
  std::uniform_int_distribution<uint32_t> px(1, 510);
  for (const auto& [packed, t] : w.l.tiles) {
    if (t.all_void) {
      continue;
    }
    // z13 tiles, and z12 tiles where z13 is missing or the cap is 12
    pmtiles_source& s = t.key.z == 13 ? s13 : s12;
    for (int n = 0; n < 20; ++n) {
      const uint32_t x = px(rng), y = px(rng);
      const PointLL p = to_lonlat(512.0 * t.key.x + x + 0.5, 512.0 * t.key.y + y + 0.5, t.key.z);
      EXPECT_NEAR(s.get(p), height(t.key, x, y), 1e-6) << t.key.z << "/" << t.key.x;
    }
  }
}

TEST(SkadiPmtilesSource, CrossTileBilinear) {
  const world& w = fixture();
  pmtiles_source s(memory(w.archive), kBigBudget);
  // corners where 4 z13 tiles meet inside the z13 area, and offsets around them
  std::vector<PointLL> pts;
  for (uint32_t tx : {2 * w.centre.x - 1, 2 * w.centre.x, 2 * w.centre.x + 1}) {
    for (uint32_t ty : {2 * w.centre.y - 1, 2 * w.centre.y, 2 * w.centre.y + 1}) {
      for (double dx : {-0.5, -0.3, 0.0, 0.25, 0.49}) {
        for (double dy : {-0.45, -0.1, 0.0, 0.3, 0.5}) {
          pts.push_back(to_lonlat(512.0 * tx + dx, 512.0 * ty + dy, 13));
        }
      }
    }
  }
  const auto got = s.get_all(pts);
  for (size_t i = 0; i < pts.size(); ++i) {
    int zoom = 0;
    const double want = oracle(w.l, pts[i].lng(), pts[i].lat(), 13, 12, &zoom);
    EXPECT_EQ(zoom, 13);
    EXPECT_NEAR(got[i], want, 1e-9);
  }
  // across the z12 tile corner of the cap-12 source, where all 4 tiles are valid
  pmtiles_source s12(memory(w.archive), kBigBudget, 12);
  const PointLL corner = to_lonlat(512.0 * w.centre.x + 0.2, 512.0 * w.centre.y - 0.3, 12);
  EXPECT_NEAR(s12.get(corner), oracle(w.l, corner.lng(), corner.lat(), 12, 12), 1e-9);
}

TEST(SkadiPmtilesSource, ZoomFallbackAtCoverageEdge) {
  const world& w = fixture();
  pmtiles_source s(memory(w.archive), kBigBudget);
  // the z13 edge is the left border of z12 column cx + 1, i.e. z13 column 2 * (cx + 1)
  const double edge = 512.0 * (2 * (w.centre.x + 1));
  const double row = 512.0 * (2 * w.centre.y) + 100.25;
  for (double dx : {-5.0, -0.6, -0.5001, -0.4999, -0.25, 0.0, 0.25, 3.0}) {
    const PointLL p = to_lonlat(edge + dx, row, 13);
    int zoom = 0;
    const double want = oracle(w.l, p.lng(), p.lat(), 13, 12, &zoom);
    // a z13 sample needs pixel centres on both sides once within half a pixel of the edge
    EXPECT_EQ(zoom, dx < -0.5 ? 13 : 12) << dx;
    EXPECT_NEAR(s.get(p), want, 1e-9) << dx;
  }
  expect_oracle(s, random_points(20000, 3), 13);
}

TEST(SkadiPmtilesSource, CapBelowArchiveMax) {
  auto [reader, reads] = counting(fixture().archive);
  pmtiles_source s(std::move(reader), kBigBudget, 12);
  const uint64_t opened = reads->reads();
  const auto pts = random_points(5000, 4);
  expect_oracle(s, pts, 12);
  // no z13 tile is ever decoded
  EXPECT_LE(reads->reads() - opened, 9u);
}

TEST(SkadiPmtilesSource, OutsideBounds) {
  const world& w = fixture();
  pmtiles_source s(memory(w.archive), kBigBudget);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  std::vector<PointLL> pts = {{0.0, 0.0},
                              {8.5, 86.0},
                              {8.5, -86.0},
                              {8.5, 85.06},
                              {nan, 47.0},
                              {8.5, nan},
                              {400.0, 47.0},
                              {-400.0, 47.0},
                              {w.min_lon - 1e-4, (w.min_lat + w.max_lat) / 2},
                              {(w.min_lon + w.max_lon) / 2, w.max_lat + 1e-4}};
  // inside the block but within half a z12 pixel of its border: some corner is always missing
  pts.push_back(to_lonlat(512.0 * (w.centre.x - 1) + 0.2, 512.0 * w.centre.y, 12));
  for (const auto& p : pts) {
    EXPECT_EQ(s.get(p), kNoDataValue) << p.lng() << "," << p.lat();
  }
  // the same points in one grouped batch, mixed with valid ones
  auto batch = pts;
  const auto inside = random_points(100, 5);
  batch.insert(batch.end(), inside.begin(), inside.end());
  std::shuffle(batch.begin(), batch.end(), std::mt19937(5));
  const auto got = s.get_all(batch);
  for (size_t i = 0; i < batch.size(); ++i) {
    const double want = oracle(w.l, batch[i].lng(), batch[i].lat(), 13, 12);
    if (want == kNoDataValue) {
      EXPECT_EQ(got[i], kNoDataValue);
    } else {
      EXPECT_NEAR(got[i], want, 1e-9);
    }
  }
}

TEST(SkadiPmtilesSource, CorruptTileThrows) {
  const world& w = fixture();
  std::vector<pmtiles_tile> tiles;
  for (const auto& [packed, t] : w.l.tiles) {
    tiles.push_back({t.key, t.key == w.centre ? std::string("RIFF-not-webp") : encode_tile(t)});
  }
  pmtiles_source s(memory(write_pmtiles(tiles)), kBigBudget, 12);
  const PointLL inside = to_lonlat(512.0 * w.centre.x + 100.5, 512.0 * w.centre.y + 100.5, 12);
  // thrown on every attempt, never cached as NODATA
  for (int i = 0; i < 2; ++i) {
    EXPECT_THROW(s.get(inside), std::runtime_error);
  }
  EXPECT_THROW(s.get_all(random_points(100, 13)), std::runtime_error);
  const PointLL other = to_lonlat(512.0 * (w.centre.x - 1) + 100.5, 512.0 * w.centre.y + 100.5, 12);
  EXPECT_NEAR(s.get(other), oracle(w.l, other.lng(), other.lat(), 12, 12), 1e-9);
}

TEST(SkadiPmtilesSource, Antimeridian) {
  // z12 tiles on both sides of 180 E; a sample within half a pixel of it blends the two
  layout l;
  const uint32_t ty = uint32_t(to_pixel(179.99, -17.0, 12).second / 512);
  for (uint32_t tx : {0u, 4095u}) {
    l.add({12, tx, ty});
  }
  std::vector<pmtiles_tile> tiles;
  for (const auto& [packed, t] : l.tiles) {
    tiles.push_back({t.key, encode_tile(t)});
  }
  pmtiles_source s(memory(write_pmtiles(tiles)), kBigBudget);
  const double world = 512.0 * 4096, row = 512.0 * ty + 200.25;
  for (double gx : {world - 0.7, world - 0.5, world - 0.3, 0.0, 0.2, 0.5}) {
    const PointLL p = to_lonlat(gx, row, 12);
    const double want = oracle(l, p.lng(), p.lat(), 12, 12);
    ASSERT_NE(want, kNoDataValue) << gx;
    EXPECT_NEAR(s.get(p), want, 1e-9) << gx;
  }
}

TEST(SkadiPmtilesSource, AllVoidTile) {
  const world& w = fixture();
  pmtiles_source s(memory(w.archive), kBigBudget);
  const tile_key v{12, w.centre.x + 1, w.centre.y + 1};
  for (double d : {1.0, 100.5, 255.0, 510.9}) {
    EXPECT_EQ(s.get(to_lonlat(512.0 * v.x + d, 512.0 * v.y + 300.0, 12)), kNoDataValue);
  }
  // half a pixel from its top border the valid row above carries the whole weight
  const PointLL above = to_lonlat(512.0 * v.x + 200.5, 512.0 * v.y + 0.25, 12);
  const tile_key up{12, v.x, v.y - 1};
  EXPECT_NEAR(s.get(above), height(up, 200, 511), 1e-6);
  const PointLL mixed = to_lonlat(512.0 * v.x + 200.3, 512.0 * v.y - 0.1, 12);
  EXPECT_NEAR(s.get(mixed), oracle(w.l, mixed.lng(), mixed.lat(), 13, 12), 1e-9);
}

TEST(SkadiPmtilesSource, BatchEqualsSingle) {
  pmtiles_source s(memory(fixture().archive), kBigBudget);
  const auto pts = random_points(3000, 6);
  const auto batch = s.get_all(pts);
  for (size_t i = 0; i < pts.size(); ++i) {
    EXPECT_EQ(s.get(pts[i]), batch[i]);
  }
  // below the grouping threshold
  const std::vector<PointLL> few(pts.begin(), pts.begin() + 7);
  const auto small = s.get_all(few);
  for (size_t i = 0; i < few.size(); ++i) {
    EXPECT_EQ(small[i], batch[i]);
  }
  EXPECT_TRUE(s.get_all({}).empty());
}

TEST(SkadiPmtilesSource, BudgetBelowWorkingSet) {
  const auto pts = random_points(5000, 8);
  auto [big_reader, big_reads] = counting(fixture().archive);
  pmtiles_source big(std::move(big_reader), kBigBudget);
  const uint64_t big_opened = big_reads->reads();
  const auto want = big.get_all(pts);
  const uint64_t big_decodes = big_reads->reads() - big_opened;
  EXPECT_LE(big_decodes, fixture().l.tiles.size());

  // room for about 2 of the 33 decoded tiles, then none at all
  for (size_t budget : {size_t(2) * 1024 * 1024 + 4096, size_t(0)}) {
    auto [reader, reads] = counting(fixture().archive);
    pmtiles_source s(std::move(reader), budget);
    const uint64_t opened = reads->reads();
    auto shuffled = pts;
    std::vector<size_t> order(pts.size());
    for (size_t i = 0; i < order.size(); ++i) {
      order[i] = i;
    }
    std::shuffle(order.begin(), order.end(), std::mt19937(9));
    for (size_t i = 0; i < order.size(); ++i) {
      shuffled[i] = pts[order[i]];
    }
    // batches of 50 so grouping can't hide the thrash
    std::vector<double> got(pts.size());
    for (size_t i = 0; i < pts.size(); i += 50) {
      const size_t n = std::min<size_t>(50, pts.size() - i);
      const auto part = s.get_all({shuffled.data() + i, n});
      std::copy(part.begin(), part.end(), got.begin() + i);
    }
    for (size_t i = 0; i < order.size(); ++i) {
      ASSERT_EQ(got[i], want[order[i]]) << budget << " " << i;
    }
    EXPECT_GT(reads->reads() - opened, big_decodes);
  }
}

TEST(SkadiPmtilesSource, ThreadStress) {
  const auto pts = random_points(20000, 10);
  pmtiles_source single(memory(fixture().leafy), kBigBudget);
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

TEST(SkadiPmtilesSource, RangeReader) {
  const world& w = fixture();
  const auto pts = random_points(4000, 11);
  pmtiles_source local(memory(w.leafy), kBigBudget);
  const auto want = local.get_all(pts);

  auto getter = std::make_shared<fake_getter>(w.leafy);
  pmtiles_source remote(std::make_unique<range_reader>(getter, "http://fake/x.pmtiles"), kBigBudget);
  const uint64_t opened = getter->requests;
  EXPECT_GE(opened, 2u);

  // a transport error mid-batch propagates and isn't cached as NODATA
  getter->set_mode(fake_getter::mode::kUnavailable);
  EXPECT_THROW(remote.get_all(pts), std::runtime_error);
  getter->set_mode(fake_getter::mode::kRange);
  EXPECT_EQ(remote.get_all(pts), want);
  const uint64_t fetched = getter->requests;
  // second pass is all cache hits
  EXPECT_EQ(remote.get_all(pts), want);
  EXPECT_EQ(getter->requests, fetched);
}

TEST(SkadiSampleCreate, LocalArchive) {
  const world& w = fixture();
  const temp_archive file(w.leafy);
  const auto pts = random_points(3000, 21);
  pmtiles_source s13(memory(w.leafy), kBigBudget);
  const auto want = s13.get_all(pts);

  EXPECT_EQ(skadi::sample::create(elevation_config(file.path))->get_all(pts), want);
  EXPECT_EQ(skadi::sample::create(file.path)->get_all(pts), want);
  auto pt = elevation_config(file.path);
  // the local file goes first, the dead URL is never read
  pt.put("additional_data.elevation_url", "http://127.0.0.1:1/x.pmtiles");
  auto local_first = skadi::sample::create(pt);
  EXPECT_EQ(local_first->get_all(pts), want);
  EXPECT_EQ(local_first->get(pts[7]), want[7]);
  // and an HGT URL doesn't turn it into HGT
  pt.put("additional_data.elevation_url", "http://127.0.0.1:1/{tilePath}");
  EXPECT_EQ(skadi::sample::create(pt)->get_all(pts), want);
}
