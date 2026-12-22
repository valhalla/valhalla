#include "pmtiles_writer.h"
#include "src/skadi/pmtiles.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <set>

using namespace valhalla;
using namespace valhalla::skadi;

namespace {

std::string tile_bytes(const tile_key& k) {
  return std::to_string(k.z) + "/" + std::to_string(k.x) + "/" + std::to_string(k.y);
}

std::string as_string(const std::vector<char>& b) {
  return std::string(b.begin(), b.end());
}

// every tile of zooms [0, max_z], with bytes naming the tile
std::vector<test::pmtiles_tile> pyramid(uint8_t max_z) {
  std::vector<test::pmtiles_tile> tiles;
  for (uint8_t z = 0; z <= max_z; ++z) {
    for (uint32_t x = 0; x < (1u << z); ++x) {
      for (uint32_t y = 0; y < (1u << z); ++y) {
        tiles.push_back({{z, x, y}, tile_bytes({z, x, y})});
      }
    }
  }
  return tiles;
}

class PmtilesArchive : public ::testing::TestWithParam<std::tuple<pmtiles_compression, size_t>> {};

} // namespace

TEST(PmtilesArchive, TileIdSpecExamples) {
  EXPECT_EQ(zxy_to_tileid({0, 0, 0}), 0);
  EXPECT_EQ(zxy_to_tileid({1, 0, 0}), 1);
  EXPECT_EQ(zxy_to_tileid({1, 0, 1}), 2);
  EXPECT_EQ(zxy_to_tileid({1, 1, 1}), 3);
  EXPECT_EQ(zxy_to_tileid({1, 1, 0}), 4);
  EXPECT_EQ(zxy_to_tileid({2, 0, 0}), 5);
  EXPECT_EQ(zxy_to_tileid({12, 3423, 1763}), 19078479);
}

TEST_P(PmtilesArchive, LocatesEveryTile) {
  test::pmtiles_writer_options options;
  options.internal_compression = std::get<0>(GetParam());
  options.leaf_entries = std::get<1>(GetParam());
  // drop every 7th tile so lookups also hit gaps
  std::vector<test::pmtiles_tile> tiles;
  std::set<uint64_t> present;
  size_t i = 0;
  for (auto& t : pyramid(5)) {
    if (i++ % 7 != 3) {
      present.insert(zxy_to_tileid(t.key));
      tiles.push_back(std::move(t));
    }
  }
  pmtiles_archive archive(std::make_unique<test::memory_reader>(test::write_pmtiles(tiles, options)));
  EXPECT_EQ(archive.header().internal_compression, options.internal_compression);

  for (uint8_t z = 0; z <= 5; ++z) {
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
                         PmtilesArchive,
                         ::testing::Combine(::testing::Values(pmtiles_compression::kNone,
                                                              pmtiles_compression::kGzip),
                                            ::testing::Values(0, 37)));

TEST(PmtilesArchive, RunLengthAndDedupe) {
  std::vector<tile_key> keys;
  for (const auto& t : pyramid(4)) {
    if (t.key.z == 4) {
      keys.push_back(t.key);
    }
  }
  std::sort(keys.begin(), keys.end(),
            [](const tile_key& a, const tile_key& b) { return zxy_to_tileid(a) < zxy_to_tileid(b); });
  // z4 tiles in id order: runs of 3 identical tiles, then a repeat of the first blob
  std::vector<test::pmtiles_tile> tiles;
  for (size_t n = 0; n < 30; ++n) {
    tiles.push_back({keys[n], n < 27 ? "run" + std::to_string(n / 3) : "run0"});
  }
  pmtiles_archive archive(std::make_unique<test::memory_reader>(test::write_pmtiles(tiles)));
  for (size_t n = 0; n < tiles.size(); ++n) {
    EXPECT_EQ(as_string(archive.tile(tiles[n].key)), tiles[n].data);
  }
  EXPECT_EQ(archive.locate(tiles[0].key), archive.locate(tiles[2].key));
  EXPECT_EQ(archive.locate(tiles[0].key)->offset, archive.locate(tiles[29].key)->offset);
  EXPECT_NE(archive.locate(tiles[2].key)->offset, archive.locate(tiles[3].key)->offset);
  EXPECT_FALSE(archive.locate(keys[30]));
}

TEST(PmtilesArchive, RootDirectoryWithinFirst16KiB) {
  const std::vector<test::pmtiles_tile> tiles = pyramid(3);
  const uint64_t root_length = parse_pmtiles_header(test::write_pmtiles(tiles)).root_dir_length;
  test::pmtiles_writer_options options;
  options.root_padding = kPmtilesHeaderAndRootSize - kPmtilesHeaderSize - root_length;
  pmtiles_archive archive(std::make_unique<test::memory_reader>(test::write_pmtiles(tiles, options)));
  EXPECT_EQ(as_string(archive.tile({3, 5, 2})), "3/5/2");

  ++options.root_padding;
  EXPECT_THROW(pmtiles_archive(
                   std::make_unique<test::memory_reader>(test::write_pmtiles(tiles, options))),
               std::runtime_error);
}

TEST(RangeReader, RejectsBadResponses) {
  test::pmtiles_writer_options options;
  options.leaf_entries = 30;
  options.internal_compression = pmtiles_compression::kGzip;
  const std::string buffer = test::write_pmtiles(pyramid(5), options);
  const std::string url = "http://example.test/a.pmtiles";
  auto getter = std::make_shared<test::fake_range_getter>(buffer);
  pmtiles_archive archive(std::make_unique<range_reader>(getter, url));
  EXPECT_EQ(as_string(archive.tile({5, 30, 1})), "5/30/1");

  range_reader reader(getter, url);
  EXPECT_EQ(reader.size(), 0);
  EXPECT_EQ(as_string(reader.read(100, 50)), buffer.substr(100, 50));
  EXPECT_EQ(as_string(reader.read(buffer.size() - 5, 10)), buffer.substr(buffer.size() - 5));

  getter->set_mode(test::fake_range_getter::mode::kFull200);
  EXPECT_THROW(reader.read(1000, 10), std::runtime_error);
  getter->set_mode(test::fake_range_getter::mode::kShort);
  EXPECT_THROW(archive.tile({5, 30, 1}), std::runtime_error);
  getter->set_mode(test::fake_range_getter::mode::kNotFound);
  try {
    reader.read(1000, 10);
    FAIL() << "404 must throw";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find(url), std::string::npos);
    EXPECT_NE(std::string(e.what()).find("404"), std::string::npos);
  }
  EXPECT_THROW(archive.tile({5, 3, 3}), std::runtime_error);
}
