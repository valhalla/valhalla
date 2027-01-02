#include "baldr/compression_utils.h"
#include "baldr/tilegetter.h"
#include "midgard/pointll.h"
#include "skadi/sample.h"
#include "src/skadi/hgt_source.h"

#include <boost/property_tree/ptree.hpp>
#include <gtest/gtest.h>
#ifdef ENABLE_LZ4
#include <lz4frame.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <random>
#include <string>
#include <vector>

using namespace valhalla;
using namespace valhalla::midgard;

namespace {

constexpr int kDim = 3601;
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
  return weight == 0 ? skadi::kNoDataValue : value / weight;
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

boost::property_tree::ptree elevation_config(const std::string& source) {
  boost::property_tree::ptree pt;
  pt.put("additional_data.elevation", source);
  return pt;
}

class HgtSource : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    dir_ = "test/data/hgt_source";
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

std::string HgtSource::dir_;

} // namespace

TEST_F(HgtSource, MatchesOracle) {
  skadi::hgt_source s(dir_);
  for (const auto& cell : kCells) {
    for (const auto& probe : random_probes(cell, 2000, 7 + cell.k)) {
      EXPECT_EQ(s.get(probe.p), oracle(cell, probe))
          << "cell k=" << cell.k << " u=" << probe.u << " v=" << probe.v;
    }
  }
}

TEST_F(HgtSource, CellCornersAndEdges) {
  skadi::hgt_source s(dir_);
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
  // pinned literals, so a shared mistake in the oracle and the sampler still fails
  EXPECT_EQ(s.get(PointLL(9.0, 47.0)), -9000);
  EXPECT_EQ(s.get(PointLL(-79.0, -1.0)), -8950);
  EXPECT_EQ(s.get(at_steps(kCells[0], 12345, kSteps).p), -9018.5059356689453);
}

TEST_F(HgtSource, VoidNeighbours) {
  skadi::hgt_source s(dir_);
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
  EXPECT_EQ(s.get(near_px(cell, 2025, 900).p), skadi::kNoDataValue);
  EXPECT_EQ(s.get(near_px(cell, 2250, 901).p), 100);
  EXPECT_EQ(s.get(near_px(cell, 2700.5, 900.5).p), skadi::kNoDataValue);
}

TEST_F(HgtSource, GetAllAcrossCells) {
  std::vector<std::pair<Probe, double>> probes;
  for (const auto& cell : kCells) {
    for (const auto& probe : random_probes(cell, 300, 100 + cell.k))
      probes.emplace_back(probe, oracle(cell, probe));
  }
  probes.emplace_back(Probe{PointLL(10.5, 10.5), 0, 0}, skadi::kNoDataValue);
  probes.emplace_back(Probe{PointLL(-180, 90), 0, 0}, skadi::kNoDataValue);
  std::shuffle(probes.begin(), probes.end(), std::mt19937(42));

  std::vector<PointLL> points;
  for (const auto& probe : probes)
    points.push_back(probe.first.p);

  skadi::hgt_source batch(dir_);
  auto all = batch.get_all(points);
  skadi::hgt_source single(dir_);
  ASSERT_EQ(all.size(), probes.size());
  for (size_t i = 0; i < probes.size(); ++i) {
    EXPECT_EQ(all[i], probes[i].second) << i;
    EXPECT_EQ(single.get(points[i]), all[i]) << i;
  }
  EXPECT_TRUE(batch.get_all({}).empty());
  EXPECT_EQ(skadi::sample::create(elevation_config("test/data/no_such_dir"))->get(PointLL(0, 0)),
            skadi::kNoDataValue);

  // a cache too small to keep a cell still samples correctly
  auto uncached = elevation_config(dir_);
  uncached.put("additional_data.elevation_cache_size", 1);
  EXPECT_EQ(skadi::sample::create(uncached)->get_all(points), all);
}

TEST_F(HgtSource, FetchesMissingCellOnce) {
  const std::string fetch_dir = dir_ + "_fetch";
  std::filesystem::create_directories(fetch_dir);
  const Cell& cell = kCells[2];
  auto getter = std::make_unique<fake_hgt_getter>();
  getter->files["/S01/S01W079.hgt"] = big_endian_grid(cell.k);
  getter->files["/N20/N20E020.hgt"] = std::vector<char>(100);
  const fake_hgt_getter& served = *getter;
  skadi::hgt_source s(fetch_dir, std::move(getter), "http://fake.test/{tilePath}");

  // points in the served cell, then runs in a cell the server lacks and one it serves short
  std::vector<PointLL> points;
  std::vector<double> want;
  for (const auto& probe : random_probes(cell, 50, 300)) {
    points.push_back(probe.p);
    want.push_back(oracle(cell, probe));
  }
  for (double lat : {10.5, 20.5}) {
    for (int i = 0; i < 20; ++i)
      points.emplace_back(lat + i * 0.01, lat);
  }
  want.resize(points.size(), skadi::kNoDataValue);
  EXPECT_EQ(s.get_all(points), want);
  // one fetch per run of points in a cell
  EXPECT_EQ(served.requests, 3);
  EXPECT_TRUE(std::filesystem::exists(fetch_dir + "/S01/S01W079.hgt"));
  EXPECT_FALSE(std::filesystem::exists(fetch_dir + "/N20/N20E020.hgt"));
  // the stored cell is sampled locally, the failed ones are retried once per call
  EXPECT_EQ(s.get_all(points), want);
  EXPECT_EQ(served.requests, 5);
  std::filesystem::remove_all(fetch_dir);
}

TEST_F(HgtSource, CorruptGzIsNoData) {
  const std::string dir = dir_ + "_corrupt";
  std::filesystem::create_directories(dir + "/N10");
  std::ofstream(dir + "/N10/N10E010.hgt.gz", std::ios::binary) << "not gzip";
  auto getter = std::make_unique<fake_hgt_getter>();
  const fake_hgt_getter& served = *getter;
  skadi::hgt_source s(dir, std::move(getter), "http://fake.test/{tilePath}");

  EXPECT_EQ(s.get(PointLL(10.5, 10.5)), skadi::kNoDataValue);
  EXPECT_EQ(s.get(PointLL(10.25, 10.75)), skadi::kNoDataValue);
  // the cell is cached without pixels, so it isn't fetched either
  EXPECT_EQ(served.requests, 0);
  std::filesystem::remove_all(dir);
}

TEST(SampleCreate, Errors) {
  auto pt = elevation_config("test/data/no_such_dir/x.pmtiles");
  EXPECT_THROW(skadi::sample::create(pt), std::runtime_error);
  pt.put("additional_data.elevation_url", "http://127.0.0.1:1/{tilePath}");
  EXPECT_THROW(skadi::sample::create(pt), std::runtime_error);
#ifndef ENABLE_WEBP
  auto remote = elevation_config("test/data/no_such_dir/");
  remote.put("additional_data.elevation_url", "http://127.0.0.1:1/x.pmtiles");
  for (const auto& config : {elevation_config("test/data/no_such.pmtiles"), remote}) {
    try {
      skadi::sample::create(config);
      ADD_FAILURE() << "no throw";
    } catch (const std::runtime_error& e) {
      EXPECT_NE(std::string(e.what()).find("ENABLE_WEBP"), std::string::npos) << e.what();
    }
  }
#endif
}

int main(int argc, char* argv[]) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
