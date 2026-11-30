#include "baldr/graphreader.h"
#include "baldr/tarindex.h"
#include "baldr/tile_extract.h"
#include "baldr/traffictile.h"
#include "midgard/sequence.h"
#include "test.h"

#include <boost/property_tree/ptree.hpp>

#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <span>
#include <string>
#include <vector>

namespace vb = valhalla::baldr;
namespace vm = valhalla::midgard;

class TestGraphReader : vb::GraphReader {
public:
  using vb::GraphReader::GetGraphTile;
  using vb::GraphReader::GetGraphTileHeader;
  using vb::GraphReader::GraphReader;
  using vb::GraphReader::tile_extract_;
};

auto config_tar = test::make_config("test/data/utrecht_tiles",
                                    {{"mjolnir.tile_extract", "test/data/utrecht_tiles/tiles.tar"}});
auto config_dir = test::make_config("test/data/utrecht_tiles");

TEST(TarIndexer, TestTrafficTar) {
  // read the tile headers from tar & dir tiles and memcmp them
  TestGraphReader reader_tar(config_tar.get_child("mjolnir"));
  vb::GraphReader reader_dir(config_dir.get_child("mjolnir"));

  for (const auto& tile_id : reader_dir.GetTileSet()) {
    auto dir_tile = reader_dir.GetGraphTile(tile_id);
    auto tar_tile = reader_tar.GetGraphTile(tile_id);

    ASSERT_EQ(memcmp(reinterpret_cast<const char*>(dir_tile->header()),
                     reinterpret_cast<const char*>(tar_tile->header()), sizeof(vb::GraphTileHeader)),
              0);
  }
}

TEST(TarIndexer, GetGraphTileHeader) {
  TestGraphReader reader_tar(config_tar.get_child("mjolnir"));
  vb::GraphReader reader_dir(config_dir.get_child("mjolnir"));

  EXPECT_FALSE(reader_dir.GetGraphTileHeader(vb::GraphId{}));
  // tile_dir graph, but no file on disk for this tile
  EXPECT_FALSE(reader_dir.GetGraphTileHeader(vb::GraphId{999999, 2, 0}));
  EXPECT_FALSE(reader_tar.GetGraphTileHeader(vb::GraphId{999999, 2, 0}));

  // tile_dir graph with a file too small to hold a header
  auto truncated_id = vb::GraphId{999998, 2, 0};
  std::filesystem::path truncated_path{"test/data/utrecht_tiles"};
  truncated_path /= vb::GraphTile::FileSuffix(truncated_id);
  {
    std::ofstream truncated_file(truncated_path, std::ios::binary);
    truncated_file << "not a tile";
  }
  EXPECT_FALSE(reader_dir.GetGraphTileHeader(truncated_id));
  std::filesystem::remove(truncated_path);

  for (const auto& tile_id : reader_dir.GetTileSet()) {
    // nothing cached yet: read from the file's header span / the mmapped extract
    auto dir_header = reader_dir.GetGraphTileHeader(tile_id);
    auto tar_header = reader_tar.GetGraphTileHeader(tile_id);
    ASSERT_TRUE(dir_header && tar_header);

    auto tile = reader_dir.GetGraphTile(tile_id);
    EXPECT_EQ(memcmp(&*dir_header, tile->header(), sizeof(vb::GraphTileHeader)), 0);
    EXPECT_EQ(memcmp(&*tar_header, tile->header(), sizeof(vb::GraphTileHeader)), 0);

    // the tile is cached now
    auto cached_header = reader_dir.GetGraphTileHeader(tile_id);
    ASSERT_TRUE(cached_header);
    EXPECT_EQ(memcmp(&*cached_header, tile->header(), sizeof(vb::GraphTileHeader)), 0);
  }
}

TEST(TarIndexer, CheckScanTar) {
  config_tar.add("mjolnir.data_processing.scan_tar", true);
  TestGraphReader reader_tar(config_tar.get_child("mjolnir"));

  ASSERT_NE(reader_tar.tile_extract_->checksum, 0);
}

namespace {

const std::string kTileDir = "test/data/utrecht_tiles";
const std::string kExtractDir = "test/data/tile_extract";

std::string read_file(const std::filesystem::path& path) {
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

// index.bin entries plus each entry's name -> data, as any tar reader sees them
struct parsed_extract_t {
  std::vector<vb::TarIndexEntry> index;
  std::map<uint64_t, std::string> data_by_offset;
  std::string first_entry;
  size_t corrupt_blocks;
};

parsed_extract_t parse_extract(const std::string& path) {
  parsed_extract_t parsed;
  vm::tar archive(path);
  parsed.corrupt_blocks =
      archive.for_each([&](const std::string& name, const char* data, size_t size) {
        if (parsed.first_entry.empty()) {
          parsed.first_entry = name;
        }
        if (name == vb::kTarIndexFile) {
          auto entries = std::span(reinterpret_cast<const vb::TarIndexEntry*>(data),
                                   size / sizeof(vb::TarIndexEntry));
          parsed.index.assign(entries.begin(), entries.end());
        } else {
          parsed.data_by_offset.emplace(data - archive.mm.get(), std::string(data, size));
        }
        return true;
      });
  return parsed;
}

class TileExtract : public ::testing::Test {
protected:
  void SetUp() override {
    std::filesystem::remove_all(kExtractDir);
  }
  void TearDown() override {
    std::filesystem::remove_all(kExtractDir);
  }
};

TEST_F(TileExtract, ListTiles) {
  const auto ids = vb::list_tiles(kTileDir);
  ASSERT_EQ(ids.size(), 3);
  // by level, then tile index
  EXPECT_EQ(ids[0], vb::GraphId(25568));
  EXPECT_EQ(ids[1], vb::GraphId(410441));
  EXPECT_EQ(ids[2], vb::GraphId(6549282));

  vb::GraphReader reader(config_dir.get_child("mjolnir"));
  const auto tile_set = reader.GetTileSet();
  EXPECT_EQ(std::unordered_set<vb::GraphId>(ids.begin(), ids.end()), tile_set);

  EXPECT_THROW(vb::list_tiles("does/not/exist"), std::runtime_error);
}

TEST_F(TileExtract, FromTileDir) {
  const auto out = kExtractDir + "/tiles.tar";
  const auto ids = vb::list_tiles(kTileDir);
  ASSERT_EQ(vb::build_tile_extract(kTileDir, out), ids.size());

  const auto parsed = parse_extract(out);
  EXPECT_EQ(parsed.corrupt_blocks, 0);
  EXPECT_EQ(parsed.first_entry, vb::kTarIndexFile);
  ASSERT_EQ(parsed.index.size(), ids.size());
  for (size_t i = 0; i < ids.size(); ++i) {
    const auto& entry = parsed.index[i];
    EXPECT_EQ(entry.tile_id, ids[i].value);
    // the offset points at the tar entry holding exactly the tile file's bytes
    const auto tile = read_file(std::filesystem::path(kTileDir) / vb::GraphTile::FileSuffix(ids[i]));
    ASSERT_TRUE(parsed.data_by_offset.count(entry.offset));
    EXPECT_EQ(entry.size, tile.size());
    EXPECT_EQ(parsed.data_by_offset.at(entry.offset), tile);
  }

  // and GraphReader serves the same tiles from it
  auto config = test::make_config(kTileDir, {{"mjolnir.tile_extract", out}});
  TestGraphReader reader_tar(config.get_child("mjolnir"));
  vb::GraphReader reader_dir(config_dir.get_child("mjolnir"));
  EXPECT_EQ(reader_tar.tile_extract_->tiles.size(), ids.size());
  for (const auto& id : ids) {
    auto tar_tile = reader_tar.GetGraphTile(id);
    auto dir_tile = reader_dir.GetGraphTile(id);
    ASSERT_TRUE(tar_tile && dir_tile);
    EXPECT_EQ(memcmp(tar_tile->header(), dir_tile->header(), sizeof(vb::GraphTileHeader)), 0);
  }
}

TEST_F(TileExtract, FromTileExtract) {
  const auto first = kExtractDir + "/first.tar";
  const auto second = kExtractDir + "/second.tar";
  vb::build_tile_extract(kTileDir, first);
  vb::build_tile_extract(first, second);
  const auto first_size = std::filesystem::file_size(first);
  EXPECT_THROW(vb::build_tile_extract(first, first), std::runtime_error);
  EXPECT_EQ(std::filesystem::file_size(first), first_size);

  const auto a = parse_extract(first);
  const auto b = parse_extract(second);
  ASSERT_EQ(a.index.size(), b.index.size());
  for (size_t i = 0; i < a.index.size(); ++i) {
    EXPECT_EQ(a.index[i].tile_id, b.index[i].tile_id);
    EXPECT_EQ(a.data_by_offset.at(a.index[i].offset), b.data_by_offset.at(b.index[i].offset));
  }
}

TEST_F(TileExtract, Selection) {
  const auto out = kExtractDir + "/tiles.tar";
  const auto ids = vb::list_tiles(kTileDir);
  // duplicates, tiles not in the source and non-base ids are fine
  const std::vector<vb::GraphId> selection{ids[2], ids[0], ids[2],
                                           vb::GraphId(ids[0].tileid(), 0, 42),
                                           vb::GraphId(999999, 2, 0)};
  ASSERT_EQ(vb::build_tile_extract(kTileDir, out, selection), 2);
  const auto parsed = parse_extract(out);
  ASSERT_EQ(parsed.index.size(), 2);
  EXPECT_EQ(parsed.index[0].tile_id, ids[0].value);
  EXPECT_EQ(parsed.index[1].tile_id, ids[2].value);

  // nothing selected doesn't write anything
  EXPECT_THROW(vb::build_tile_extract(kTileDir, kExtractDir + "/empty.tar",
                                      {vb::GraphId(999999, 2, 0)}),
               std::runtime_error);
  EXPECT_FALSE(std::filesystem::exists(kExtractDir + "/empty.tar"));
}

TEST_F(TileExtract, Traffic) {
  const auto tiles = kExtractDir + "/tiles.tar";
  const auto traffic = kExtractDir + "/traffic.tar";
  vb::build_tile_extract(kTileDir, tiles);
  ASSERT_EQ(vb::build_traffic_extract(tiles, traffic), 3);

  const auto parsed = parse_extract(traffic);
  EXPECT_EQ(parsed.corrupt_blocks, 0);
  EXPECT_EQ(parsed.first_entry, vb::kTarIndexFile);

  vb::GraphReader reader_dir(config_dir.get_child("mjolnir"));
  ASSERT_EQ(parsed.index.size(), 3);
  for (const auto& entry : parsed.index) {
    const auto tile = reader_dir.GetGraphTile(vb::GraphId(entry.tile_id));
    ASSERT_TRUE(tile);
    const auto edge_count = tile->header()->directededgecount();
    EXPECT_EQ(entry.size, sizeof(vb::TrafficTileHeader) + edge_count * sizeof(vb::TrafficSpeed));

    const auto& data = parsed.data_by_offset.at(entry.offset);
    vb::TrafficTileHeader header;
    std::memcpy(&header, data.data(), sizeof(header));
    EXPECT_EQ(header.tile_id, entry.tile_id);
    EXPECT_EQ(header.last_update, 0);
    EXPECT_EQ(header.directed_edge_count, edge_count);
    EXPECT_EQ(header.traffic_tile_version, vb::TRAFFIC_TILE_VERSION);
    EXPECT_EQ(data.find_first_not_of('\0', sizeof(header)), std::string::npos);
  }

  // the same skeleton from the tile dir, and GraphReader picks it up
  const auto traffic_from_dir = kExtractDir + "/traffic_from_dir.tar";
  vb::build_traffic_extract(kTileDir, traffic_from_dir);
  const auto from_dir = parse_extract(traffic_from_dir);
  ASSERT_EQ(from_dir.index.size(), parsed.index.size());
  for (size_t i = 0; i < parsed.index.size(); ++i) {
    EXPECT_EQ(from_dir.data_by_offset.at(from_dir.index[i].offset),
              parsed.data_by_offset.at(parsed.index[i].offset));
  }

  auto config = test::make_config(kTileDir, {{"mjolnir.tile_extract", tiles},
                                             {"mjolnir.traffic_extract", traffic}});
  TestGraphReader reader_tar(config.get_child("mjolnir"));
  EXPECT_EQ(reader_tar.tile_extract_->traffic_tiles.size(), 3);
}

} // namespace
