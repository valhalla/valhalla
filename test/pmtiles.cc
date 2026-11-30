#include "pmtiles_writer.h"
#include "src/skadi/pmtiles.h"

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <random>
#include <set>

using namespace valhalla;
using namespace valhalla::skadi;
using fake_getter = ::test::fake_range_getter;
using ::test::memory_reader;
using ::test::pmtiles_tile;
using ::test::pmtiles_writer_options;
using ::test::tileid_to_zxy;
using ::test::write_pmtiles;

namespace {

std::string tile_bytes(const tile_key& k) {
  return std::to_string(k.z) + "/" + std::to_string(k.x) + "/" + std::to_string(k.y);
}

std::string as_string(const std::vector<char>& b) {
  return std::string(b.begin(), b.end());
}

// every tile of zooms [0, max_z], with bytes naming the tile
std::vector<pmtiles_tile> pyramid(uint8_t max_z) {
  std::vector<pmtiles_tile> tiles;
  for (uint8_t z = 0; z <= max_z; ++z) {
    for (uint32_t x = 0; x < (1u << z); ++x) {
      for (uint32_t y = 0; y < (1u << z); ++y) {
        tiles.push_back({{z, x, y}, tile_bytes({z, x, y})});
      }
    }
  }
  return tiles;
}

TEST(PmtilesTileId, SpecExamples) {
  EXPECT_EQ(zxy_to_tileid({0, 0, 0}), 0);
  EXPECT_EQ(zxy_to_tileid({1, 0, 0}), 1);
  EXPECT_EQ(zxy_to_tileid({1, 0, 1}), 2);
  EXPECT_EQ(zxy_to_tileid({1, 1, 1}), 3);
  EXPECT_EQ(zxy_to_tileid({1, 1, 0}), 4);
  EXPECT_EQ(zxy_to_tileid({2, 0, 0}), 5);
  EXPECT_EQ(zxy_to_tileid({12, 3423, 1763}), 19078479);
  EXPECT_EQ(tileid_to_zxy(19078479), (tile_key{12, 3423, 1763}));
}

TEST(PmtilesTileId, RoundTrip) {
  uint64_t expected = 0;
  for (uint8_t z = 0; z <= 9; ++z) {
    std::set<uint64_t> ids;
    for (uint32_t x = 0; x < (1u << z); ++x) {
      for (uint32_t y = 0; y < (1u << z); ++y) {
        const uint64_t id = zxy_to_tileid({z, x, y});
        ids.insert(id);
        EXPECT_EQ(tileid_to_zxy(id), (tile_key{z, x, y}));
      }
    }
    // ids of a zoom are a dense range right after the previous zoom
    EXPECT_EQ(ids.size(), uint64_t(1) << (2 * z));
    EXPECT_EQ(*ids.begin(), expected);
    expected += uint64_t(1) << (2 * z);
    EXPECT_EQ(*ids.rbegin(), expected - 1);
  }

  std::mt19937_64 rng(42);
  for (int i = 0; i < 100000; ++i) {
    const uint8_t z = 10 + rng() % 22;
    const uint64_t n = uint64_t(1) << z;
    const tile_key k{z, static_cast<uint32_t>(rng() % n), static_cast<uint32_t>(rng() % n)};
    EXPECT_EQ(tileid_to_zxy(zxy_to_tileid(k)), k);
  }
  const uint32_t last = (uint32_t(1) << 31) - 1;
  EXPECT_EQ(tileid_to_zxy(zxy_to_tileid({31, last, last})), (tile_key{31, last, last}));
}

TEST(PmtilesTileId, Invalid) {
  EXPECT_THROW(zxy_to_tileid({32, 0, 0}), std::invalid_argument);
  EXPECT_THROW(zxy_to_tileid({3, 8, 0}), std::invalid_argument);
  EXPECT_THROW(zxy_to_tileid({3, 0, 8}), std::invalid_argument);
  EXPECT_THROW(zxy_to_tileid({0, 1, 0}), std::invalid_argument);
}

TEST(PmtilesHeader, Fields) {
  const std::string archive =
      write_pmtiles({{{3, 1, 2}, "a"}, {{5, 7, 9}, "b"}, {{5, 7, 10}, "b"}}, {});
  const auto h = parse_pmtiles_header(std::span<const char>(archive.data(), archive.size()));
  EXPECT_EQ(h.root_dir_offset, kPmtilesHeaderSize);
  EXPECT_EQ(h.min_zoom, 3);
  EXPECT_EQ(h.max_zoom, 5);
  EXPECT_EQ(h.tile_type, pmtiles_tile_type::kWebp);
  EXPECT_EQ(h.internal_compression, pmtiles_compression::kNone);
  EXPECT_EQ(h.tile_compression, pmtiles_compression::kNone);
  EXPECT_EQ(h.archive_end(), archive.size());
}

TEST(PmtilesHeader, BadInputThrows) {
  const std::string good = write_pmtiles({{{0, 0, 0}, "x"}});
  {
    std::string bad = good;
    bad[0] = 'X';
    memory_reader reader(bad);
    EXPECT_THROW(pmtiles_archive{reader}, std::runtime_error);
  }
  for (char version : {2, 4}) {
    std::string bad = good;
    bad[7] = version;
    memory_reader reader(bad);
    EXPECT_THROW(pmtiles_archive{reader}, std::runtime_error);
  }
  {
    std::string bad = good;
    bad[97] = static_cast<char>(pmtiles_compression::kBrotli);
    memory_reader reader(bad);
    EXPECT_THROW(pmtiles_archive{reader}, std::runtime_error);
  }
  {
    memory_reader reader(good.substr(0, 100));
    EXPECT_THROW(pmtiles_archive{reader}, std::runtime_error);
  }
  {
    // sections promise more bytes than the archive has
    memory_reader reader(good.substr(0, good.size() - 1));
    EXPECT_THROW(pmtiles_archive{reader}, std::runtime_error);
  }
  {
    std::string bad = good;
    bad[101] = 40;
    memory_reader reader(bad);
    EXPECT_THROW(pmtiles_archive{reader}, std::runtime_error);
  }
}

TEST(PmtilesDirectory, TruncatedThrows) {
  std::vector<pmtiles_entry> entries = {{5, 0, 10, 1}, {9, 10, 3, 2}, {300, 2, 4, 1}};
  const std::string dir = test::pmtiles_encode_directory(entries, pmtiles_compression::kNone);
  const auto parsed = parse_pmtiles_directory(dir, pmtiles_compression::kNone);
  ASSERT_EQ(parsed.size(), 3);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(parsed[i].tile_id, entries[i].tile_id);
    EXPECT_EQ(parsed[i].offset, entries[i].offset);
    EXPECT_EQ(parsed[i].length, entries[i].length);
    EXPECT_EQ(parsed[i].run_length, entries[i].run_length);
  }
  EXPECT_THROW(parse_pmtiles_directory(std::span<const char>(dir.data(), dir.size() - 1),
                                       pmtiles_compression::kNone),
               std::runtime_error);
  const std::string gz = test::pmtiles_encode_directory(entries, pmtiles_compression::kGzip);
  EXPECT_EQ(parse_pmtiles_directory(gz, pmtiles_compression::kGzip).size(), 3);
  EXPECT_THROW(parse_pmtiles_directory(std::span<const char>(gz.data(), gz.size() / 2),
                                       pmtiles_compression::kGzip),
               std::runtime_error);
  EXPECT_THROW(parse_pmtiles_directory(dir, pmtiles_compression::kGzip), std::runtime_error);
}

class PmtilesLayout : public ::testing::TestWithParam<std::tuple<pmtiles_compression, size_t>> {};

TEST_P(PmtilesLayout, LocatesEveryTile) {
  pmtiles_writer_options options;
  options.internal_compression = std::get<0>(GetParam());
  options.leaf_entries = std::get<1>(GetParam());
  // drop every 7th tile so lookups also hit gaps
  std::vector<pmtiles_tile> tiles;
  std::set<uint64_t> present;
  size_t i = 0;
  for (auto& t : pyramid(6)) {
    if (i++ % 7 != 3) {
      present.insert(zxy_to_tileid(t.key));
      tiles.push_back(std::move(t));
    }
  }
  memory_reader reader(write_pmtiles(tiles, options));
  pmtiles_archive archive(reader);
  EXPECT_EQ(reader.reads(), 2u);
  EXPECT_EQ(archive.header().internal_compression, options.internal_compression);

  for (uint8_t z = 0; z <= 6; ++z) {
    for (uint32_t x = 0; x < (1u << z); ++x) {
      for (uint32_t y = 0; y < (1u << z); ++y) {
        const tile_key k{z, x, y};
        if (present.count(zxy_to_tileid(k))) {
          EXPECT_EQ(as_string(archive.tile(k)), tile_bytes(k));
          EXPECT_TRUE(archive.locate(k));
        } else {
          EXPECT_FALSE(archive.locate(k));
          EXPECT_TRUE(archive.tile(k).empty());
        }
      }
    }
  }
  EXPECT_FALSE(archive.locate({7, 0, 0}));
  EXPECT_FALSE(archive.locate({3, 8, 0}));
  EXPECT_FALSE(archive.locate({40, 0, 0}));
  EXPECT_TRUE(archive.tile({7, 0, 0}).empty());
}

INSTANTIATE_TEST_SUITE_P(Layouts,
                         PmtilesLayout,
                         ::testing::Combine(::testing::Values(pmtiles_compression::kNone,
                                                              pmtiles_compression::kGzip),
                                            ::testing::Values(0, 1, 37, 1000)));

TEST(PmtilesArchive, RunLengthAndDedupe) {
  std::vector<pmtiles_tile> tiles;
  // z4 tiles in id order: runs of 3 identical tiles, then a repeat of the first blob
  for (uint64_t id = zxy_to_tileid({4, 0, 0}), n = 0; n < 30; ++id, ++n) {
    tiles.push_back({tileid_to_zxy(id), n < 27 ? "run" + std::to_string(n / 3) : "run0"});
  }
  const std::string buffer = write_pmtiles(tiles);
  memory_reader reader(buffer);
  pmtiles_archive archive(reader);
  for (size_t n = 0; n < tiles.size(); ++n) {
    EXPECT_EQ(as_string(archive.tile(tiles[n].key)), tiles[n].data);
  }
  EXPECT_EQ(archive.locate(tiles[0].key), archive.locate(tiles[2].key));
  EXPECT_EQ(archive.locate(tiles[0].key)->offset, archive.locate(tiles[29].key)->offset);
  EXPECT_NE(archive.locate(tiles[2].key)->offset, archive.locate(tiles[3].key)->offset);
  EXPECT_FALSE(archive.locate(tileid_to_zxy(zxy_to_tileid({4, 0, 0}) + 30)));
}

TEST(PmtilesArchive, BoundedLeafCache) {
  pmtiles_writer_options options;
  options.leaf_entries = 10;
  auto tiles = pyramid(5);
  memory_reader reader(write_pmtiles(tiles, options));
  // a leaf over the budget isn't cached, so every lookup reads its leaf again
  pmtiles_archive archive(reader, 1);
  const uint64_t opened = reader.reads();
  for (int pass = 0; pass < 2; ++pass) {
    for (const auto& t : tiles) {
      EXPECT_TRUE(archive.locate(t.key));
    }
  }
  EXPECT_EQ(reader.reads() - opened, 2 * tiles.size());

  memory_reader fresh(reader.buffer());
  pmtiles_archive roomy(fresh);
  ASSERT_EQ(fresh.reads(), opened);
  for (int pass = 0; pass < 2; ++pass) {
    for (const auto& t : tiles) {
      EXPECT_TRUE(roomy.locate(t.key));
    }
  }
  EXPECT_EQ(fresh.reads() - opened, (tiles.size() + 9) / 10);
}

TEST(PmtilesMmapReader, ReadsFile) {
  const auto path =
      std::filesystem::temp_directory_path() /
      ("pmtiles_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) + "_" +
       std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".pmtiles");
  pmtiles_writer_options options;
  options.leaf_entries = 20;
  const std::string buffer = write_pmtiles(pyramid(5), options);
  {
    std::ofstream out(path, std::ios::binary);
    out.write(buffer.data(), buffer.size());
  }
  {
    mmap_reader reader(path.string());
    EXPECT_EQ(reader.size(), buffer.size());
    EXPECT_THROW(reader.read(buffer.size() - 1, 2), std::runtime_error);
    EXPECT_TRUE(reader.read(buffer.size(), 0).empty());
    std::vector<char> held;
    {
      pmtiles_archive archive(reader);
      EXPECT_EQ(as_string(archive.tile({5, 17, 3})), "5/17/3");
      held = archive.tile({5, 1, 2});
    }
    EXPECT_EQ(as_string(held), "5/1/2");
  }
  std::filesystem::remove(path);
  EXPECT_THROW(mmap_reader(path.string()), std::runtime_error);
}

TEST(PmtilesRangeReader, ReadsRanges) {
  pmtiles_writer_options options;
  options.leaf_entries = 30;
  options.internal_compression = pmtiles_compression::kGzip;
  const std::string buffer = write_pmtiles(pyramid(5), options);
  auto getter = std::make_shared<fake_getter>(buffer);
  range_reader reader(getter, "http://example.test/a.pmtiles");
  EXPECT_EQ(reader.size(), 0);

  // the header, then the root directory
  pmtiles_archive archive(reader);
  EXPECT_EQ(getter->requests, 2u);
  EXPECT_EQ(as_string(archive.tile({5, 30, 1})), "5/30/1");
  EXPECT_EQ(as_string(reader.read(100, 50)), buffer.substr(100, 50));

  getter->set_mode(fake_getter::mode::kFull200);
  EXPECT_THROW(reader.read(1000, 10), std::runtime_error);
  getter->set_mode(fake_getter::mode::kShort);
  EXPECT_THROW(reader.read(1000, 10), std::runtime_error);
  getter->set_mode(fake_getter::mode::kNotFound);
  try {
    reader.read(1000, 10);
    FAIL() << "404 must throw";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("http://example.test/a.pmtiles"), std::string::npos);
    EXPECT_NE(std::string(e.what()).find("404"), std::string::npos);
  }
  EXPECT_THROW(archive.tile({5, 3, 3}), std::runtime_error);
}

TEST(PmtilesRangeReader, RejectsAtOpen) {
  const std::string buffer = write_pmtiles(pyramid(2));
  for (auto mode :
       {fake_getter::mode::kFull200, fake_getter::mode::kShort, fake_getter::mode::kNotFound}) {
    auto getter = std::make_shared<fake_getter>(buffer);
    getter->set_mode(mode);
    range_reader reader(getter, "u");
    EXPECT_THROW(pmtiles_archive{reader}, std::runtime_error);
  }
}

} // namespace
