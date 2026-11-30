#include "baldr/compression_utils.h"
#include "baldr/tilegetter.h"
#include "midgard/pointll.h"
#include "midgard/sequence.h"
#include "pixels.h"
#include "skadi/sample.h"

#include <boost/property_tree/ptree.hpp>
#include <gtest/gtest.h>
#ifdef ENABLE_LZ4
#include <lz4frame.h>
#endif
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <numeric>
#include <random>
#include <string>
#include <thread>
#include <vector>

using namespace valhalla;
using namespace valhalla::midgard;

namespace {

constexpr int kDim = 3601;
constexpr double kNoData = -32768;
// lat/lon step of 2^-20 deg: u and v are exact multiples of 2^-16 px, weights stay exact
constexpr int64_t kSteps = int64_t(1) << 20;

enum class Fmt { Raw, Gz, Lz4 };

struct Cell {
  int lat;
  int lon;
  int k;
  Fmt fmt;
};

const std::vector<Cell> kCells = {
    {46, 8, 0, Fmt::Raw},
#ifdef ENABLE_LZ4
    {47, 9, 3, Fmt::Lz4},
#else
    {47, 9, 3, Fmt::Gz},
#endif
    {-1, -79, 4, Fmt::Gz},
};

// in cell k=0, the 2x2 block at row 900, col 1800 + 225 * i has i void corners (|v| > 16384)
constexpr int kVoidRow = 900;
constexpr int kVoidCol = 1800;
const std::map<std::pair<int, int>, int16_t> kOverrides = {
    {{900, 2025}, 16385},  {{900, 2026}, 16384},  {{901, 2025}, -16384}, {{901, 2026}, 12},
    {{900, 2250}, -16385}, {{900, 2251}, -32768}, {{901, 2250}, 100},    {{901, 2251}, -200},
    {{900, 2475}, 32767},  {{900, 2476}, -32768}, {{901, 2475}, 16385},  {{901, 2476}, -16384},
    {{900, 2700}, -32768}, {{900, 2701}, 16385},  {{901, 2700}, -16385}, {{901, 2701}, -32767},
};

TEST(Sample, no_data) {
  // check the no data value
  skadi::sample s("test/data/this_is_not_a_directory");
  EXPECT_EQ(skadi::get_no_data_value(), -32768) << "No data value should be -32768";

  EXPECT_EQ(s.get(PointLL(0.0, 0.0)), skadi::get_no_data_value())
      << "Asked for point with no data should be no data value";

  EXPECT_EQ(s.get(PointLL(200.0, 200.0)), skadi::get_no_data_value())
      << "Asked for point outside of valid range";
}

TEST(Sample, create_tile) {
  // its annoying to have to get actual data but its also very boring to test with fake data
  // so we get some real data build the tests and then create the data on the fly
  // get the real tile and run the tests against it uncommenting the log infos in src/sample.cc
  // wget -q -O - http://s3.amazonaws.com/mapzen.valhalla/elevation/N40/N40W077.hgt.gz | gunzip >
  // test/data/N40W077.hgt hack the tests to run against that and turn that into something we can
  // build a tile out of grep -E '{[0-9,]+}' test/*.log | sed -e "s/.*{/{/g" | sort -n | tr '\n' ','
  // | sed -e "s/^/#include<cstdint>\n#include<unordered_map>\nstd::unordered_map<size_t,int16_t>
  // pixels {/g" -e "s/$/};/g" > test/pixels.h
  std::vector<int16_t> tile(3601 * 3601, 0);
  for (const auto& p : pixels) {
    tile[p.first] = p.second;
  }

  std::ofstream file("test/data/sample/N40/N40W077.hgt", std::ios::binary | std::ios::trunc);
  file.write(static_cast<const char*>(static_cast<void*>(tile.data())),
             sizeof(int16_t) * tile.size());

  // input for gzip
  auto src_func = [&tile](z_stream& s) -> int {
    s.next_in = static_cast<Byte*>(static_cast<void*>(tile.data()));
    s.avail_in = static_cast<unsigned int>(tile.size() * sizeof(int16_t));
    return Z_FINISH;
  };

  // output for gzip
  std::vector<char> dst_buffer(13000, 0);
  std::ofstream gzfile("test/data/samplegz/N40/N40W077.hgt.gz", std::ios::binary | std::ios::trunc);
  auto dst_func = [&dst_buffer, &gzfile](z_stream& s) -> void {
    // move these bytes to their final resting place
    auto chunk = s.total_out - gzfile.tellp();
    gzfile.write(static_cast<const char*>(static_cast<void*>(dst_buffer.data())), chunk);
    // if more input is coming
    if (s.avail_in > 0) {
      s.next_out = static_cast<Byte*>(static_cast<void*>(dst_buffer.data()));
      s.avail_out = dst_buffer.size();
    }
  };

  // gzip it
  EXPECT_TRUE(baldr::deflate(src_func, dst_func)) << "Can't write gzipped elevation tile";

#ifdef ENABLE_LZ4
  // lz4 it
  std::vector<char> lz4_buffer(tile.size() * sizeof(int16_t) * 2, 0);
  size_t out_bytes =
      LZ4F_compressFrame(lz4_buffer.data(), lz4_buffer.size(), static_cast<const void*>(tile.data()),
                         sizeof(int16_t) * tile.size(), NULL);
  EXPECT_TRUE(!LZ4F_isError(out_bytes) && out_bytes > 0) << "Can't write lz4 elevation tile";

  std::ofstream lzfile("test/data/samplelz4/N40/N40W077.hgt.lz4", std::ios::binary | std::ios::trunc);
  lzfile.write(static_cast<const char*>(static_cast<void*>(lz4_buffer.data())), out_bytes);
#endif
}

void _get(const std::string& location) {
  // check a single point
  skadi::sample s(location);
  EXPECT_NEAR(490, s.get(PointLL(-76.503915, 40.678783)), 1.0);

  // check a point near the edge of a tile
  EXPECT_NEAR(134, s.get(PointLL(-76.9, 40.0)), 1.0);

  // check a bunch
  std::vector<PointLL> postings = {
      {-76.537011, 40.723872}, // 300m
      {-76.537011, 40.726872}, // 350m
      {-76.537011, 40.729872}, // 450m
      {-76.537011, 40.732872}, // 325m
      {-76.537011, 40.735872}  // 250m
  };
  double riemann_sum = 0;
  auto heights = s.get_all(postings);
  for (const auto height : heights) {
    EXPECT_NE(height, skadi::get_no_data_value()) << "Should have heights for all of these points";
    riemann_sum += height;
  }
  EXPECT_NEAR(riemann_sum, 1675, 100) << "Area under discretized curve isn't right";
}

TEST(Sample, get) {
  _get("test/data/sample");
};

TEST(Sample, getgz) {
  _get("test/data/samplegz");
};

#ifdef ENABLE_LZ4
TEST(Sample, getlz4) {
  _get("test/data/samplelz4");
};
#endif

struct testable_sample_t : public skadi::sample {
  testable_sample_t(const std::string& dir) : sample(dir) {
    {
      midgard::sequence<int16_t> s("test/data/blah.hgt", true);
      // first row is 1's second is 2's
      for (size_t i = 0; i < 3601 * 2; ++i)
        s.push_back(((i / 3601 + 1) & 0xFF) << 8);
      for (size_t i = 0; i < 3601 * (3601 - 2); ++i)
        s.push_back(((-32768 & 0xFF) << 8) | ((-32768 >> 8) & 0xFF));
    }
    add_single_tile("test/data/blah.hgt");
  }

  static uint16_t get_tile_index(const PointLL& coord) {
    return skadi::sample::get_tile_index(coord);
  }

  bool store(const std::string& path, const std::vector<char>& raw_data) {
    return skadi::sample::store(path, raw_data);
  }
};

TEST(Sample, edges) {
  testable_sample_t s("");

  // check 4 pixels
  auto n = .5f / 3600;
  float v = s.get(PointLL(-180.f + n, -89.f - n));

  EXPECT_NEAR(v, 1.5f, 0.1f);

  // check 2 pixels
  v = s.get(PointLL(-180.f + n, -89.f - n * 3));
  EXPECT_NEAR(v, 2.f, 0.1f);

  // check 0 pixels
  v = s.get(PointLL(-180.f + n, -89.f - n * 5));
  EXPECT_EQ(v, skadi::get_no_data_value()) << "Wrong value at location";
}

TEST(Sample, lazy_load) {
  // make sure there is no data there
  { std::ofstream file("test/data/sample/N00/N00E000.hgt", std::ios::binary | std::ios::trunc); }
  skadi::sample s("test/data/sample");
  EXPECT_EQ(s.get(PointLL(0.503915, 0.678783)), skadi::get_no_data_value())
      << "Asked for point with no data should be no data value";

  // put data there
  {
    std::vector<int16_t> tile(3601 * 3601, 0);
    for (const auto& p : pixels)
      tile[p.first] = p.second;
    std::ofstream file("test/data/sample/N00/N00E000.hgt", std::ios::binary | std::ios::trunc);
    file.write(static_cast<const char*>(static_cast<void*>(tile.data())),
               sizeof(int16_t) * tile.size());
  }

  // make sure there is now data there
  EXPECT_NEAR(490, s.get(PointLL(1 - 0.503915, 0.678783)), 1.0);
}

TEST(Sample, hgt_file_name) {
  // A mix of coordinates in each hemisphere and indices above and below 32767
  // (There was a bug where the 16-bit index was converted to a signed value and would be invalid)
  const auto long_island_index =
      testable_sample_t::get_tile_index(midgard::PointLL{-73.512143, 40.646556});
  ASSERT_EQ(valhalla::skadi::get_hgt_file_name(long_island_index), "/N40/N40W074.hgt");

  const auto equador_index =
      testable_sample_t::get_tile_index(midgard::PointLL{-78.504476, -0.212297});
  ASSERT_EQ(valhalla::skadi::get_hgt_file_name(equador_index), "/S01/S01W079.hgt");

  const auto brisbane_index =
      testable_sample_t::get_tile_index(midgard::PointLL{152.967888, -27.533658});
  ASSERT_EQ(valhalla::skadi::get_hgt_file_name(brisbane_index), "/S28/S28E152.hgt");

  const auto tokyo_index = testable_sample_t::get_tile_index(midgard::PointLL{139.737345, 35.628096});
  ASSERT_EQ(valhalla::skadi::get_hgt_file_name(tokyo_index), "/N35/N35E139.hgt");

  const auto amsterdam_index =
      testable_sample_t::get_tile_index(midgard::PointLL{4.898484, 52.380697});
  ASSERT_EQ(valhalla::skadi::get_hgt_file_name(amsterdam_index), "/N52/N52E004.hgt");
}

TEST(Sample, store) {
  // create tiles
  std::vector<int16_t> tile(3601 * 3601, 0);
  for (const auto& p : pixels) {
    tile[p.first] = p.second;
  }
  {
    std::ofstream file("test/data/sample/N00/N00E005.hgt", std::ios::binary | std::ios::trunc);
    file.write(static_cast<const char*>(static_cast<void*>(tile.data())),
               sizeof(int16_t) * tile.size());
  }

  {
    testable_sample_t s("test/data/sample");

    EXPECT_TRUE(s.store("/N00/N00E005.hgt", {}));
    EXPECT_TRUE(s.store("/N00/N00E005.hgt.gz", {}));

    // can be archived only with ".gz" format.
    EXPECT_FALSE(s.store("/N00/N00E005.hgt.tar", {}));

    // empty file
    EXPECT_FALSE(s.store("/N00/N00E009.hgt", {}));
  } // destroy s (drops mmaps) before removing the files on Windows

  std::error_code ec;
  std::filesystem::remove("test/data/sample/N00/N00E009.hgt", ec);
  std::filesystem::remove("test/data/sample/N00/N00E005.hgt", ec);
  std::filesystem::remove("test/data/sample/N00/N00E005.hgt.gz", ec);
}

int16_t height(int k, int r, int c) {
  if (k == 0) {
    auto it = kOverrides.find({r, c});
    if (it != kOverrides.end())
      return it->second;
  }
  return static_cast<int16_t>(3 * c - 2 * r + (r * 31 + c * 17) % 97 + 50 * k - 2000);
}

std::string cell_path(const std::string& dir, const Cell& cell) {
  auto name = skadi::get_hgt_file_name(static_cast<uint16_t>((cell.lat + 90) * 360 + cell.lon + 180));
  const char* ext = cell.fmt == Fmt::Gz ? ".gz" : cell.fmt == Fmt::Lz4 ? ".lz4" : "";
  return dir + name + ext;
}

std::vector<char> big_endian_grid(int k) {
  std::vector<char> bytes(2 * kDim * kDim);
  for (int r = 0; r < kDim; ++r) {
    for (int c = 0; c < kDim; ++c) {
      auto v = static_cast<uint16_t>(height(k, r, c));
      size_t i = 2 * (static_cast<size_t>(r) * kDim + c);
      bytes[i] = static_cast<char>(v >> 8);
      bytes[i + 1] = static_cast<char>(v & 0xFF);
    }
  }
  return bytes;
}

std::vector<char> gzip(std::vector<char>& raw) {
  std::vector<char> out(raw.size() + raw.size() / 100 + 1024);
  size_t written = 0;
  auto src = [&raw](z_stream& s) -> int {
    s.next_in = reinterpret_cast<Byte*>(raw.data());
    s.avail_in = static_cast<unsigned int>(raw.size());
    return Z_FINISH;
  };
  auto dst = [&out, &written](z_stream& s) {
    if (s.total_out == 0) {
      s.next_out = reinterpret_cast<Byte*>(out.data());
      s.avail_out = static_cast<unsigned int>(out.size());
    }
    written = s.total_out;
  };
  EXPECT_TRUE(baldr::deflate(src, dst, Z_BEST_SPEED));
  out.resize(written);
  return out;
}

void write_cell(const std::string& dir, const Cell& cell) {
  auto path = cell_path(dir, cell);
  std::filesystem::create_directories(std::filesystem::path(path).parent_path());
  auto bytes = big_endian_grid(cell.k);
  if (cell.fmt == Fmt::Gz) {
    bytes = gzip(bytes);
  } else if (cell.fmt == Fmt::Lz4) {
#ifdef ENABLE_LZ4
    std::vector<char> out(LZ4F_compressFrameBound(bytes.size(), nullptr));
    size_t n = LZ4F_compressFrame(out.data(), out.size(), bytes.data(), bytes.size(), nullptr);
    ASSERT_FALSE(LZ4F_isError(n));
    out.resize(n);
    bytes = std::move(out);
#endif
  }
  std::ofstream f(path, std::ios::binary | std::ios::trunc);
  f.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
}

struct Probe {
  PointLL p;
  double u;
  double v;
};

// lng = lon + mu / 2^20, lat = lat + 1 - mv / 2^20; mv = 2^20 is the integer latitude
Probe at_steps(const Cell& cell, int64_t mu, int64_t mv) {
  EXPECT_TRUE(mu >= 0 && mu < kSteps && mv >= 1 && mv <= kSteps);
  PointLL p(cell.lon + double(mu) / kSteps, cell.lat + 1 - double(mv) / kSteps);
  Probe probe{p, mu * 3600.0 / kSteps, mv * 3600.0 / kSteps};
  EXPECT_EQ((p.lng() - std::floor(p.lng())) * (kDim - 1), probe.u);
  EXPECT_EQ((1.0 - (p.lat() - std::floor(p.lat()))) * (kDim - 1), probe.v);
  EXPECT_EQ(std::floor(p.lng()), cell.lon);
  EXPECT_EQ(std::floor(p.lat()), cell.lat);
  return probe;
}

// nearest step point to pixel coords (u, v); exact for multiples of 225 px
Probe near_px(const Cell& cell, double u, double v) {
  return at_steps(cell, std::llround(u * kSteps / 3600), std::llround(v * kSteps / 3600));
}

// Bilinear on the formula, voids dropped and renormalised, no row below the last.
// Exact weights keep every sum exact, so the order of operations is free.
double oracle(const Cell& cell, const Probe& probe) {
  const int x = static_cast<int>(std::floor(probe.u)), y = static_cast<int>(std::floor(probe.v));
  const double fx = probe.u - x, fy = probe.v - y;
  const double w[4] = {(1 - fx) * (1 - fy), fx * (1 - fy), (1 - fx) * fy, fx * fy};
  const int rows[4] = {y, y, y + 1, y + 1};
  const int cols[4] = {x, x + 1, x, x + 1};
  double value = 0, weight = 0;
  for (int i = 0; i < 4; ++i) {
    if (rows[i] >= kDim)
      continue;
    int16_t h = height(cell.k, rows[i], cols[i]);
    if (h > 16384 || h < -16384)
      continue;
    value += h * w[i];
    weight += w[i];
  }
  return weight == 0 ? kNoData : value / weight;
}

class HgtSample : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    dir_ = "test/data/hgt_sample_" + std::to_string(getpid());
    for (const auto& cell : kCells)
      write_cell(dir_, cell);
  }
  static void TearDownTestSuite() {
    std::filesystem::remove_all(dir_);
  }

  static std::vector<Probe> random_probes(const Cell& cell, size_t n, uint32_t seed) {
    std::mt19937 gen(seed);
    std::uniform_int_distribution<int64_t> mu(0, kSteps - 1), mv(1, kSteps);
    std::vector<Probe> probes;
    for (size_t i = 0; i < n; ++i)
      probes.push_back(at_steps(cell, mu(gen), mv(gen)));
    return probes;
  }

  static std::string dir_;
};

std::string HgtSample::dir_;

TEST_F(HgtSample, RandomPointsMatchOracle) {
  skadi::sample s(dir_);
  for (const auto& cell : kCells) {
    for (const auto& probe : random_probes(cell, 2000, 7 + cell.k)) {
      EXPECT_EQ(s.get(probe.p), oracle(cell, probe))
          << "cell k=" << cell.k << " u=" << probe.u << " v=" << probe.v;
    }
  }
}

TEST_F(HgtSample, CornersAndEdges) {
  skadi::sample s(dir_);
  for (const auto& cell : kCells) {
    const std::vector<Probe> probes = {
        at_steps(cell, 0, 1),          at_steps(cell, kSteps - 1, 1),
        at_steps(cell, 0, kSteps),     at_steps(cell, kSteps - 1, kSteps),
        at_steps(cell, kSteps - 1, 7), near_px(cell, 0, 1800.5),
        near_px(cell, 3599.5, 1800.5), near_px(cell, 1800.5, 0.5),
        near_px(cell, 1800, 1800),     near_px(cell, 225, 3375),
    };
    for (const auto& probe : probes) {
      EXPECT_EQ(s.get(probe.p), oracle(cell, probe))
          << "cell k=" << cell.k << " u=" << probe.u << " v=" << probe.v;
    }
  }
}

TEST_F(HgtSample, IntegerLatLonTakesLastRow) {
  skadi::sample s(dir_);
  for (const auto& cell : kCells) {
    // integer lat gives v = 3600, the southern row alone; no row below it is read
    EXPECT_EQ(s.get(PointLL(cell.lon, cell.lat)), height(cell.k, kDim - 1, 0)) << cell.k;
    for (int64_t mu : {int64_t(1), int64_t(12345), kSteps / 2, kSteps - 1}) {
      auto probe = at_steps(cell, mu, kSteps);
      EXPECT_EQ(probe.p.lat(), cell.lat);
      EXPECT_EQ(s.get(probe.p), oracle(cell, probe)) << cell.k << " mu=" << mu;
    }
  }
  // pinned literals, so a shared mistake in the oracle and the sampler still fails
  EXPECT_EQ(s.get(PointLL(9.0, 47.0)), -9000);
  EXPECT_EQ(s.get(PointLL(-79.0, -1.0)), -8950);
  EXPECT_EQ(s.get(at_steps(kCells[0], 12345, kSteps).p), -9018.5059356689453);
}

TEST_F(HgtSample, VoidNeighbours) {
  skadi::sample s(dir_);
  const Cell& cell = kCells[0];
  for (int voids = 0; voids <= 4; ++voids) {
    const int x = kVoidCol + 225 * voids;
    for (double fx : {0.0, 0.25, 0.5, 0.75}) {
      for (double fy : {0.0, 0.25, 0.5, 0.75}) {
        auto probe = near_px(cell, x + fx, kVoidRow + fy);
        ASSERT_EQ(std::floor(probe.u), x);
        ASSERT_EQ(std::floor(probe.v), kVoidRow);
        EXPECT_EQ(s.get(probe.p), oracle(cell, probe)) << voids << " voids at " << fx << "," << fy;
      }
    }
  }
  // pinned literals, so a shared mistake in the oracle and the sampler still fails
  EXPECT_EQ(s.get(near_px(cell, 2025.25, 900.25).p), 1.7191902099487995);
  EXPECT_EQ(s.get(near_px(cell, 2250.5, 900.5).p), -50.3753662109375);
  EXPECT_EQ(s.get(near_px(cell, 2475.75, 900.75).p), -16384);
  EXPECT_EQ(s.get(near_px(cell, 2025, 900).p), kNoData);
  EXPECT_EQ(s.get(near_px(cell, 2250, 901).p), 100);
  EXPECT_EQ(s.get(near_px(cell, 2700.5, 900.5).p), kNoData);
}

TEST_F(HgtSample, MissingCellIsNoData) {
  skadi::sample s(dir_);
  EXPECT_EQ(s.get(PointLL(10.5, 10.5)), kNoData);
  EXPECT_EQ(s.get(PointLL(-77.5, -0.5)), kNoData);
  auto all = s.get_all(std::vector<PointLL>{{10.5, 10.5}, {8.5, 46.5}, {-77.5, -0.5}});
  ASSERT_EQ(all.size(), 3u);
  EXPECT_EQ(all[0], kNoData);
  EXPECT_EQ(all[1], oracle(kCells[0], at_steps(kCells[0], kSteps / 2, kSteps / 2)));
  EXPECT_EQ(all[2], kNoData);
  EXPECT_TRUE(s.get_all({}).empty());
  // lat 90 at lon -180 gives the cell index of an empty tile
  EXPECT_EQ(s.get(PointLL(-180, 90)), kNoData);
  EXPECT_EQ(s.get_all(std::vector<PointLL>{{-180, 90}, {-180, 90}}), std::vector<double>(2, kNoData));
}

TEST_F(HgtSample, GetAllMatchesGetInShuffledOrder) {
  std::vector<std::pair<Probe, double>> probes;
  for (const auto& cell : kCells) {
    for (const auto& probe : random_probes(cell, 300, 100 + cell.k))
      probes.emplace_back(probe, oracle(cell, probe));
  }
  probes.emplace_back(Probe{PointLL(10.5, 10.5), 0, 0}, kNoData);
  std::shuffle(probes.begin(), probes.end(), std::mt19937(42));

  std::vector<PointLL> points;
  for (const auto& probe : probes)
    points.push_back(probe.first.p);

  skadi::sample batch(dir_);
  auto all = batch.get_all(points);
  skadi::sample single(dir_);
  ASSERT_EQ(all.size(), probes.size());
  for (size_t i = 0; i < probes.size(); ++i) {
    EXPECT_EQ(all[i], probes[i].second) << i;
    EXPECT_EQ(single.get(points[i]), all[i]) << i;
  }
}

TEST_F(HgtSample, ConcurrentCompressedSampling) {
  std::vector<PointLL> points;
  for (const auto& cell : kCells) {
    if (cell.fmt == Fmt::Raw)
      continue;
    for (const auto& probe : random_probes(cell, 500, 200 + cell.k))
      points.push_back(probe.p);
  }
  const std::vector<double> reference = skadi::sample(dir_).get_all(points);

  skadi::sample shared(dir_);
  constexpr int kThreads = 8;
  std::vector<std::vector<double>> results(kThreads);
  std::vector<std::vector<size_t>> orders(kThreads);
  std::vector<std::thread> threads;
  for (int t = 0; t < kThreads; ++t) {
    orders[t].resize(points.size());
    std::iota(orders[t].begin(), orders[t].end(), 0);
    std::shuffle(orders[t].begin(), orders[t].end(), std::mt19937(t));
    threads.emplace_back([&, t] {
      std::vector<PointLL> mine;
      for (size_t i : orders[t])
        mine.push_back(points[i]);
      if (t % 2) {
        results[t] = shared.get_all(mine);
      } else {
        for (const auto& p : mine)
          results[t].push_back(shared.get(p));
      }
    });
  }
  for (auto& thread : threads)
    thread.join();

  for (int t = 0; t < kThreads; ++t) {
    ASSERT_EQ(results[t].size(), points.size());
    for (size_t j = 0; j < points.size(); ++j)
      EXPECT_EQ(results[t][j], reference[orders[t][j]]) << "thread " << t << " point " << j;
  }
}

// serves HGT files by name and counts the requests
class fake_hgt_getter : public baldr::tile_getter_t {
public:
  GET_response_t get(const std::string& url, const uint64_t, const uint64_t) override {
    ++requests;
    GET_response_t r;
    for (const auto& [name, bytes] : files) {
      if (url.ends_with(name)) {
        r.status_ = status_code_t::SUCCESS;
        r.http_code_ = 200;
        r.bytes_ = bytes;
        return r;
      }
    }
    r.http_code_ = 404;
    return r;
  }
  HEAD_response_t head(const std::string&, header_mask_t) override {
    return {};
  }

  std::map<std::string, std::vector<char>> files;
  int requests = 0;
};

struct fetching_sample : public skadi::sample {
  fetching_sample(const boost::property_tree::ptree& pt, std::unique_ptr<fake_hgt_getter> getter)
      : skadi::sample(pt) {
    remote_loader_ = std::move(getter);
  }
};

TEST_F(HgtSample, FetchesMissingCellOnce) {
  const std::string fetch_dir = dir_ + "_fetch";
  std::filesystem::create_directories(fetch_dir);
  boost::property_tree::ptree pt;
  pt.put("additional_data.elevation", fetch_dir);
  pt.put("additional_data.elevation_url", "http://fake.test/{tilePath}");
  const Cell& cell = kCells[2];
  auto getter = std::make_unique<fake_hgt_getter>();
  getter->files["/S01/S01W079.hgt"] = big_endian_grid(cell.k);
  const fake_hgt_getter& served = *getter;
  fetching_sample s(pt, std::move(getter));

  // points in the served cell, then a run of points in a cell the server doesn't have
  std::vector<PointLL> points;
  std::vector<double> want;
  for (const auto& probe : random_probes(cell, 50, 300)) {
    points.push_back(probe.p);
    want.push_back(oracle(cell, probe));
  }
  for (int i = 0; i < 20; ++i) {
    points.emplace_back(10.5 + i * 0.01, 10.5);
    want.push_back(kNoData);
  }
  EXPECT_EQ(s.get_all(points), want);
  // one fetch per cell: the missing one isn't asked again within the call
  EXPECT_EQ(served.requests, 2);
  EXPECT_TRUE(std::filesystem::exists(fetch_dir + "/S01/S01W079.hgt"));
  // the stored cell is sampled locally, the missing one is retried once per call
  EXPECT_EQ(s.get_all(points), want);
  EXPECT_EQ(served.requests, 3);
  std::filesystem::remove_all(fetch_dir);
}

} // namespace

int main(int argc, char* argv[]) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
