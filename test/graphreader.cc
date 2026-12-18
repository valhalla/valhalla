#include "baldr/graphreader.h"
#include "baldr/connectivity_map.h"
#include "baldr/tilehierarchy.h"
#include "loki/worker.h"
#include "test.h"
#include "thor/worker.h"

#include <boost/property_tree/ptree.hpp>
#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>

using namespace valhalla::baldr;

namespace {

class test_cache : public SimpleTileCache {
public:
  using SimpleTileCache::cache_size_;
  using SimpleTileCache::max_cache_size_;
  using SimpleTileCache::SimpleTileCache;
};

// returns the given HTTP codes in order, then repeats the last one
class scripted_tile_getter_t : public tile_getter_t {
public:
  explicit scripted_tile_getter_t(std::vector<long> http_codes) : http_codes_(std::move(http_codes)) {
  }

  GET_response_t get(const std::string&, const uint64_t, const uint64_t) override {
    GET_response_t response;
    response.http_code_ = http_codes_[std::min(requests, http_codes_.size() - 1)];
    ++requests;
    if (response.http_code_ == 200) {
      GraphTileHeader header;
      header.set_end_offset(sizeof(header));
      const auto* bytes = reinterpret_cast<const char*>(&header);
      response.bytes_.assign(bytes, bytes + sizeof(header));
      response.status_ = status_code_t::SUCCESS;
    }
    return response;
  }

  HEAD_response_t head(const std::string&, header_mask_t) override {
    return {};
  }

  size_t requests = 0;

private:
  std::vector<long> http_codes_;
};

boost::property_tree::ptree tile_url_config() {
  boost::property_tree::ptree pt;
  pt.put("tile_url", "http://tiles.invalid/{tilePath}");
  return pt;
}

TEST(TileUrl, FailureIsNotRequestedAgain) {
  for (long http_code : {400, 401, 403, 404, 410}) {
    SCOPED_TRACE(http_code);
    auto getter = std::make_unique<scripted_tile_getter_t>(std::vector<long>{http_code, 200});
    const auto& requests = getter->requests;
    GraphReader reader(tile_url_config(), std::move(getter));
    const GraphId tile_id(746, 2, 0);

    EXPECT_EQ(reader.GetGraphTile(tile_id), nullptr);
    reader.ClearRetryableFailures();
    EXPECT_EQ(reader.GetGraphTile(tile_id), nullptr);
    EXPECT_EQ(requests, 1);
  }
}

TEST(TileUrl, RetryableFailureIsRequestedAgainAfterClear) {
  for (long http_code : {0, 408, 429, 500, 502, 503, 504}) {
    SCOPED_TRACE(http_code);
    auto getter = std::make_unique<scripted_tile_getter_t>(std::vector<long>{http_code, 200});
    const auto& requests = getter->requests;
    GraphReader reader(tile_url_config(), std::move(getter));
    const GraphId tile_id(746, 2, 0);

    EXPECT_EQ(reader.GetGraphTile(tile_id), nullptr);
    EXPECT_EQ(reader.GetGraphTile(tile_id), nullptr);
    EXPECT_EQ(requests, 1);

    reader.ClearRetryableFailures();
    EXPECT_NE(reader.GetGraphTile(tile_id), nullptr);
    EXPECT_EQ(requests, 2);
  }
}

TEST(TileUrl, WorkersClearRetryableFailuresAfterEachRequest) {
  const auto config = test::make_config("test/data/tile_url", {{"loki.use_connectivity", "false"}});
  auto getter = std::make_unique<scripted_tile_getter_t>(std::vector<long>{503, 503, 200});
  const auto& requests = getter->requests;
  auto reader = std::make_shared<GraphReader>(tile_url_config(), std::move(getter));
  valhalla::loki::loki_worker_t loki_worker(config, reader);
  valhalla::thor::thor_worker_t thor_worker(config, reader);
  const GraphId tile_id(746, 2, 0);

  EXPECT_EQ(reader->GetGraphTile(tile_id), nullptr);
  loki_worker.cleanup();
  EXPECT_EQ(reader->GetGraphTile(tile_id), nullptr);
  thor_worker.cleanup();
  EXPECT_NE(reader->GetGraphTile(tile_id), nullptr);
  EXPECT_EQ(requests, 3);
}

TEST(SimpleCache, QueryByPointOutOfRangeLL) {
  boost::property_tree::ptree pt;
  pt.put("tile_dir", "test/gphrdr_test");
  GraphReader reader(pt);

  // Latitude out of range
  EXPECT_TRUE(reader.GetGraphTile({60.0f, 100.0f}) == nullptr)
      << "Out of range LL should return nullptr";

  // Out of range longitude
  EXPECT_TRUE(reader.GetGraphTile({460.0f, 60.0f}) == nullptr)
      << "Out of range LL should return nullptr";
}

test_cache make_cache(size_t cache_size) {
  return {cache_size};
}

TEST(SimpleCache, CacheLimitsZeroSizeOvercommited) {
  EXPECT_FALSE(make_cache(0).OverCommitted());
}

TEST(SimpleCache, CacheLimitsMinSizeOvercommited) {
  EXPECT_FALSE(make_cache(1).OverCommitted());
}

TEST(SimpleCache, CacheLimitsOvercommitBasic) {
  auto cache = make_cache(10);
  cache.cache_size_ = 20;
  EXPECT_TRUE(cache.OverCommitted());

  cache.cache_size_ = 1;
  cache.max_cache_size_ = 0;
  EXPECT_TRUE(cache.OverCommitted());
}

TEST(SimpleCache, CacheLimitsNoOvercommitAfterClear) {
  auto cache = make_cache(10);
  cache.cache_size_ = cache.max_cache_size_ + 1;
  EXPECT_TRUE(cache.OverCommitted());
  cache.Clear();
  EXPECT_FALSE(cache.OverCommitted());
}

void touch_tile(const uint32_t tile_id, const std::string& tile_dir, uint8_t level) {
  auto suffix = GraphTile::FileSuffix({tile_id, level, 0});
  std::filesystem::path fullpath{tile_dir};
  fullpath.append(suffix);
  std::filesystem::create_directories(fullpath.parent_path());
  std::ofstream{fullpath, std::ios::binary | std::ios::app};
}

TEST(ConnectivityMap, Basic) {
  // get the property tree to create some tiles
  boost::property_tree::ptree pt;
  pt.put("tile_dir", "test/gphrdr_test");
  std::string tile_dir = pt.get<std::string>("tile_dir");
  for (const auto& level : {TileHierarchy::levels()[2], TileHierarchy::GetTransitLevel()}) {
    std::filesystem::remove_all(tile_dir);

    // looks like this (XX) means no tile there:
    /*
     *     XX d1 XX XX
     *     XX d0 XX XX
     *     a2 XX c0 XX
     *     a0 a1 XX b0
     *
     */

    // create some empty files with tile names
    uint32_t a0 = 0;
    touch_tile(a0, tile_dir, level.level);

    uint32_t a1 = level.tiles.RightNeighbor(a0);
    touch_tile(a1, tile_dir, level.level);

    uint32_t a2 = level.tiles.TopNeighbor(a0);
    touch_tile(a2, tile_dir, level.level);

    uint32_t b0 = level.tiles.RightNeighbor(level.tiles.RightNeighbor(a1));
    touch_tile(b0, tile_dir, level.level);

    uint32_t c0 = level.tiles.TopNeighbor(level.tiles.RightNeighbor(a1));
    touch_tile(c0, tile_dir, level.level);

    uint32_t d0 = level.tiles.TopNeighbor(level.tiles.RightNeighbor(a2));
    touch_tile(d0, tile_dir, level.level);

    uint32_t d1 = level.tiles.TopNeighbor(d0);
    touch_tile(d1, tile_dir, level.level);

    // check that it looks right
    connectivity_map_t conn(pt);

    EXPECT_EQ(conn.get_color({a0, level.level, 0}), conn.get_color({a1, level.level, 0}))
        << "a's should be connected";
    EXPECT_EQ(conn.get_color({a0, level.level, 0}), conn.get_color({a2, level.level, 0}))
        << "a's should be connected";
    EXPECT_EQ(conn.get_color({a1, level.level, 0}), conn.get_color({a2, level.level, 0}))
        << "a's should be connected";
    EXPECT_EQ(conn.get_color({d0, level.level, 0}), conn.get_color({d1, level.level, 0}))
        << "d's should be connected";
    EXPECT_NE(conn.get_color({c0, level.level, 0}), conn.get_color({a1, level.level, 0}))
        << "c is disjoint";
    EXPECT_NE(conn.get_color({b0, level.level, 0}), conn.get_color({a0, level.level, 0}))
        << "b is disjoint";
    EXPECT_NE(conn.get_color({a2, level.level, 0}), conn.get_color({d0, level.level, 0}))
        << "a is disjoint from d";

    std::filesystem::remove_all(tile_dir);
  }
}

class TestGraphMemory final : public GraphMemory {
public:
  TestGraphMemory() : memory_(sizeof(GraphTileHeader)) {
    data = const_cast<char*>(memory_.data());
    size = memory_.size();
  }

private:
  const std::vector<char> memory_;
};

struct TestGraphTile : public GraphTile {
  TestGraphTile(GraphId id, size_t size) {
    memory_ = std::make_unique<const TestGraphMemory>();
    header_ = reinterpret_cast<GraphTileHeader*>(memory_->data);
    header_->set_graphid(id);
    header_->set_end_offset(size);
  }
};

static void
CheckGraphTile(const graph_tile_ptr& tile, const GraphId& expected_id, size_t expected_size) {
  ASSERT_NE(tile, nullptr);
  EXPECT_EQ(tile->header()->graphid().value, expected_id.value);
  EXPECT_EQ(tile->header()->end_offset(), expected_size);
}

TEST(SimpleCache, Clear) {
  SimpleTileCache cache(400);

  GraphId id1(100, 2, 0);
  auto tile1 = cache.Put(id1, graph_tile_ptr{new TestGraphTile(id1, 123)}, 123);
  EXPECT_EQ(cache.Get(id1), tile1);
  CheckGraphTile(tile1, id1, 123);

  EXPECT_FALSE(cache.OverCommitted());

  GraphId id2(300, 1, 0);
  graph_tile_ptr tile2 = cache.Put(id2, graph_tile_ptr{new TestGraphTile(id2, 200)}, 200);
  EXPECT_EQ(cache.Get(id2), tile2);
  CheckGraphTile(tile2, id2, 200);

  EXPECT_FALSE(cache.OverCommitted());

  GraphId id3(1000, 0, 0);
  auto tile3 = cache.Put(id3, graph_tile_ptr{new TestGraphTile(id3, 500)}, 500);
  EXPECT_EQ(cache.Get(id3), tile3);
  CheckGraphTile(tile3, id3, 500);

  EXPECT_TRUE(cache.OverCommitted());

  // Check if inserted values are correct

  auto returned2 = cache.Get({300, 1, 0});
  CheckGraphTile(returned2, id2, 200);
  auto returned1 = cache.Get({100, 2, 0});
  CheckGraphTile(returned1, id1, 123);
  auto returned3 = cache.Get({1000, 0, 0});
  CheckGraphTile(returned3, id3, 500);

  EXPECT_TRUE(cache.Contains(id1));
  EXPECT_TRUE(cache.Contains(id2));
  EXPECT_TRUE(cache.Contains(id3));

  cache.Clear();

  EXPECT_FALSE(cache.OverCommitted());

  EXPECT_FALSE(cache.Contains(id1));
  EXPECT_FALSE(cache.Contains(id2));
  EXPECT_FALSE(cache.Contains(id3));

  EXPECT_EQ(cache.Get(id1), nullptr);
  EXPECT_EQ(cache.Get(id2), nullptr);
  EXPECT_EQ(cache.Get(id3), nullptr);
}

TEST(SimpleCache, Trim) {
  SimpleTileCache cache(400);

  GraphId id1(100, 2, 0);
  auto tile1 = cache.Put(id1, graph_tile_ptr{new TestGraphTile(id1, 123)}, 123);
  EXPECT_EQ(cache.Get(id1), tile1);
  CheckGraphTile(tile1, id1, 123);

  EXPECT_FALSE(cache.OverCommitted());

  GraphId id2(300, 1, 0);
  auto tile2 = cache.Put(id2, graph_tile_ptr{new TestGraphTile(id2, 200)}, 200);
  EXPECT_EQ(cache.Get(id2), tile2);
  CheckGraphTile(tile2, id2, 200);

  EXPECT_FALSE(cache.OverCommitted());

  GraphId id3(1000, 0, 0);
  auto tile3 = cache.Put(id3, graph_tile_ptr{new TestGraphTile(id3, 500)}, 500);
  EXPECT_EQ(cache.Get(id3), tile3);
  CheckGraphTile(tile3, id3, 500);

  EXPECT_TRUE(cache.OverCommitted());

  // Check if inserted values are correct

  auto returned2 = cache.Get({300, 1, 0});
  CheckGraphTile(returned2, id2, 200);
  auto returned1 = cache.Get({100, 2, 0});
  CheckGraphTile(returned1, id1, 123);
  auto returned3 = cache.Get({1000, 0, 0});
  CheckGraphTile(returned3, id3, 500);

  EXPECT_TRUE(cache.Contains(id1));
  EXPECT_TRUE(cache.Contains(id2));
  EXPECT_TRUE(cache.Contains(id3));

  cache.Trim();

  EXPECT_FALSE(cache.OverCommitted());

  EXPECT_FALSE(cache.Contains(id1));
  EXPECT_FALSE(cache.Contains(id2));
  EXPECT_FALSE(cache.Contains(id3));

  EXPECT_EQ(cache.Get(id1), nullptr);
  EXPECT_EQ(cache.Get(id2), nullptr);
  EXPECT_EQ(cache.Get(id3), nullptr);
}

TEST(CacheLruHard, Creation) {
  TileCacheLRU zero_limit_cache(0, TileCacheLRU::MemoryLimitControl::HARD);
  TileCacheLRU cache(1023, TileCacheLRU::MemoryLimitControl::HARD);
  TileCacheLRU big_cache(1073741824, TileCacheLRU::MemoryLimitControl::HARD);
}

TEST(CacheLruHard, InsertSingleItemBiggerThanCacheSize) {
  TileCacheLRU cache(1023, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId id1(100, 2, 0);

  EXPECT_THROW(cache.Put(id1, graph_tile_ptr{new TestGraphTile(id1, 2000)}, 2000),
               std::runtime_error);
  EXPECT_EQ(cache.Get(id1), nullptr);
  EXPECT_FALSE(cache.Contains(id1));
}

TEST(CacheLruHard, InsertCacheFullOneshot) {
  const size_t tile1_size = 1234;

  TileCacheLRU cache(tile1_size, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId tile1_id(1000, 1, 0);
  auto tile1 =
      cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);
  EXPECT_EQ(cache.Get(tile1_id), tile1);
  EXPECT_FALSE(cache.OverCommitted());

  CheckGraphTile(tile1, tile1_id, tile1_size);
  EXPECT_TRUE(cache.Contains(tile1_id));
}

TEST(CacheLruHard, InsertCacheFull) {
  TileCacheLRU cache(10000, TileCacheLRU::MemoryLimitControl::HARD);

  const size_t tile1_size = 4000;
  GraphId tile1_id(1000, 1, 0);
  auto tile1 =
      cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);
  EXPECT_EQ(cache.Get(tile1_id), tile1);
  CheckGraphTile(tile1, tile1_id, tile1_size);

  const size_t tile2_size = 6000;
  GraphId tile2_id(33, 2, 0);
  auto tile2 =
      cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);
  EXPECT_EQ(cache.Get(tile2_id), tile2);
  CheckGraphTile(tile2, tile2_id, tile2_size);

  EXPECT_FALSE(cache.OverCommitted());

  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
}

TEST(CacheLruHard, InsertNoEviction) {
  TileCacheLRU cache(1023, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId id1(100, 2, 0);
  auto tile1 = cache.Put(id1, graph_tile_ptr{new TestGraphTile(id1, 123)}, 123);
  EXPECT_EQ(cache.Get(id1), tile1);
  CheckGraphTile(tile1, id1, 123);

  GraphId id2(300, 1, 0);
  auto tile2 = cache.Put(id2, graph_tile_ptr{new TestGraphTile(id2, 200)}, 200);
  EXPECT_EQ(cache.Get(id2), tile2);
  CheckGraphTile(tile2, id2, 200);

  GraphId id3(1000, 0, 0);
  auto tile3 = cache.Put(id3, graph_tile_ptr{new TestGraphTile(id3, 500)}, 500);
  EXPECT_EQ(cache.Get(id3), tile3);
  CheckGraphTile(tile3, id3, 500);

  // Check if inserted values are correct

  auto returned2 = cache.Get({300, 1, 0});
  CheckGraphTile(returned2, id2, 200);

  auto returned1 = cache.Get({100, 2, 0});
  CheckGraphTile(returned1, id1, 123);

  auto returned3 = cache.Get({1000, 0, 0});
  CheckGraphTile(returned3, id3, 500);

  // Make sure tiles we have never cached are not found
  EXPECT_EQ(cache.Get({1345, 1, 0}), nullptr);
  EXPECT_EQ(cache.Get({100, 1, 0}), nullptr);
  EXPECT_EQ(cache.Get({0, 0, 0}), nullptr);
}

TEST(CacheLruHard, InsertWithEvictionBasic) {
  TileCacheLRU cache(500, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId tile1_id(1000, 1, 0);
  const size_t tile1_size = 200;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 250;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  GraphId tile3_id(1, 1, 0);
  const size_t tile3_size = 45;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile3_size)}, tile3_size);

  EXPECT_TRUE(cache.Contains(tile3_id));
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));

  // Add an insertion which now requires the eviction
  // The first inserted items should be evicted here (id1)

  GraphId tile4_id(400, 2, 0);
  const size_t tile4_size = 20;
  cache.Put(tile4_id, graph_tile_ptr{new TestGraphTile(tile4_id, tile4_size)}, tile4_size);

  EXPECT_FALSE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
  EXPECT_TRUE(cache.Contains(tile3_id));
  EXPECT_TRUE(cache.Contains(tile4_id));

  // Now we access an entry that would be evicted next
  // to promote its position in the LRU list and change eviction order

  auto returned2 = cache.Get(tile2_id);
  CheckGraphTile(returned2, tile2_id, tile2_size);

  GraphId tile5_id(999, 1, 0);
  const size_t tile5_size = 200;
  cache.Put(tile5_id, graph_tile_ptr{new TestGraphTile(tile5_id, tile5_size)}, tile5_size);

  // Expecting the next eviction of tile3 since tile1 has been just accessed

  EXPECT_FALSE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
  EXPECT_FALSE(cache.Contains(tile3_id));
  EXPECT_TRUE(cache.Contains(tile4_id));
  EXPECT_TRUE(cache.Contains(tile5_id));

  EXPECT_EQ(cache.Get(tile1_id), nullptr);
  EXPECT_EQ(cache.Get(tile3_id), nullptr);

  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  CheckGraphTile(cache.Get(tile4_id), tile4_id, tile4_size);
  CheckGraphTile(cache.Get(tile5_id), tile5_id, tile5_size);
}

TEST(CacheLruHard, OverwriteSameSize) {
  TileCacheLRU cache(500, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId tile1_id(1000, 1, 0);
  const size_t tile1_size = 200;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 250;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  GraphId tile3_id(1, 1, 0);
  const size_t tile3_size = 45;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile3_size)}, tile3_size);

  // overwrite with a new object and same size
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  CheckGraphTile(cache.Get(tile3_id), tile3_id, tile3_size);
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
  EXPECT_TRUE(cache.Contains(tile3_id));
}

TEST(CacheLruHard, OverwriteSmallerSize) {
  TileCacheLRU cache(500, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId tile1_id(1000, 1, 0);
  const size_t tile1_size = 200;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 250;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  GraphId tile3_id(1, 1, 0);
  const size_t tile3_size = 45;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile3_size)}, tile3_size);

  const size_t tile4_size = 8;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile4_size)}, tile4_size);

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  CheckGraphTile(cache.Get(tile3_id), tile3_id, tile4_size);
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
  EXPECT_TRUE(cache.Contains(tile3_id));
}

TEST(CacheLruHard, OverwriteBiggerSizeNoEviction) {
  TileCacheLRU cache(500, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId tile1_id(1000, 1, 0);
  const size_t tile1_size = 200;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 250;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  GraphId tile3_id(1, 1, 0);
  const size_t tile3_size = 20;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile3_size)}, tile3_size);

  const size_t tile4_size = 45;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile4_size)}, tile4_size);

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  CheckGraphTile(cache.Get(tile3_id), tile3_id, tile4_size);
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
  EXPECT_TRUE(cache.Contains(tile3_id));
}

TEST(CacheLruHard, OverwriteBiggerSizeEvictionOne) {
  TileCacheLRU cache(500, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId tile1_id(1000, 1, 0);
  const size_t tile1_size = 200;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 250;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  GraphId tile3_id(1, 1, 0);
  const size_t tile3_size = 45;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile3_size)}, tile3_size);

  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
  EXPECT_TRUE(cache.Contains(tile3_id));

  // Add an insertion which now requires the eviction
  // The first inserted items should be evicted here (id1)
  // Note, we are not inserting a new entry but updating the existing one (id2)

  const size_t tile4_size = 260;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile4_size)}, tile4_size);

  EXPECT_FALSE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
  EXPECT_TRUE(cache.Contains(tile3_id));

  EXPECT_EQ(cache.Get(tile1_id), nullptr);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile4_size);
  CheckGraphTile(cache.Get(tile3_id), tile3_id, tile3_size);
}

TEST(CacheLruHard, OverwriteBiggerSizeEvictionMultiple) {
  TileCacheLRU cache(500, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId tile1_id(1000, 1, 0);
  const size_t tile1_size = 200;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 250;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  GraphId tile3_id(1, 1, 0);
  const size_t tile3_size = 45;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile3_size)}, tile3_size);

  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
  EXPECT_TRUE(cache.Contains(tile3_id));

  // Add an insertion which now requires the eviction
  // The first inserted items should be evicted here (id1)
  // Note, we are not inserting a new entry but updating the existing one (id2)
  // The new size is picked such that it should be the only item remaining in the cache

  const size_t tile4_size = 480;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile4_size)}, tile4_size);

  EXPECT_FALSE(cache.Contains(tile1_id));
  EXPECT_FALSE(cache.Contains(tile3_id));
  EXPECT_TRUE(cache.Contains(tile2_id));

  EXPECT_EQ(cache.Get(tile1_id), nullptr);
  EXPECT_EQ(cache.Get(tile3_id), nullptr);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile4_size);
}

TEST(CacheLruHard, InsertWithEvictionEntireCache) {
  TileCacheLRU cache(1000, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId tile1_id(1000, 1, 0);
  const size_t tile1_size = 200;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 300;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  GraphId tile3_id(1, 1, 0);
  const size_t tile3_size = 900;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile3_size)}, tile3_size);

  EXPECT_TRUE(cache.Contains(tile3_id));
  EXPECT_FALSE(cache.Contains(tile1_id));
  EXPECT_FALSE(cache.Contains(tile2_id));

  auto returned3 = cache.Get(tile3_id);
  CheckGraphTile(returned3, tile3_id, tile3_size);

  EXPECT_EQ(cache.Get(tile1_id), nullptr);
  EXPECT_EQ(cache.Get(tile2_id), nullptr);
}

TEST(CacheLruHard, MixedInsertOverwrite) {
  TileCacheLRU cache(4000, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId tile1_id(1000, 1, 0);
  const size_t tile1_size = 1000;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 300;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);

  GraphId tile3_id(1, 1, 0);
  const size_t tile3_size = 900;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile3_size)}, tile3_size);

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile3_id), tile3_id, tile3_size);

  const size_t tile4_size = 123;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile4_size)}, tile4_size);

  GraphId tile5_id(1234, 1, 0);
  const size_t tile5_size = 200;
  cache.Put(tile5_id, graph_tile_ptr{new TestGraphTile(tile5_id, tile5_size)}, tile5_size);

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  CheckGraphTile(cache.Get(tile3_id), tile3_id, tile4_size);
  CheckGraphTile(cache.Get(tile5_id), tile5_id, tile5_size);
}

TEST(CacheLruHard, MixedInsertOverwriteEvict) {
  TileCacheLRU cache(500, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId tile1_id(1000, 1, 0);
  const size_t tile1_size = 200;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 250;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  // bump tile1 (with get)
  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);

  GraphId tile3_id(1, 1, 0);
  const size_t tile3_size = 45;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile3_size)}, tile3_size);

  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
  EXPECT_TRUE(cache.Contains(tile3_id));

  // Add an insertion which now requires the eviction
  // Expecting id2 to get evicted
  // Note, we are not inserting a new entry but updating the existing one (id3)

  const size_t tile4_size = 255;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile4_size)}, tile4_size);

  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_FALSE(cache.Contains(tile2_id));
  EXPECT_TRUE(cache.Contains(tile3_id));

  EXPECT_EQ(cache.Get(tile2_id), nullptr);
  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile3_id), tile3_id, tile4_size);
}

TEST(CacheLruHard, ClearBasic) {
  TileCacheLRU cache(2000, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId tile1_id(10, 1, 0);
  const size_t tile1_size = 500;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 123;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));

  cache.Clear();

  EXPECT_FALSE(cache.Contains(tile1_id));
  EXPECT_FALSE(cache.Contains(tile2_id));
  EXPECT_EQ(cache.Get(tile1_id), nullptr);
  EXPECT_EQ(cache.Get(tile2_id), nullptr);
}

TEST(CacheLruHard, TrimBasic) {
  // Trim should not have any effect on the cache with hard memory limit policy
  TileCacheLRU cache(2000, TileCacheLRU::MemoryLimitControl::HARD);

  GraphId tile1_id(10, 1, 0);
  const size_t tile1_size = 500;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 123;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));

  cache.Trim();

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
}

TEST(CacheLruSoft, InsertBecomeOvercommittedTrim) {
  TileCacheLRU cache(2000, TileCacheLRU::MemoryLimitControl::SOFT);

  GraphId tile1_id(10, 1, 0);
  const size_t tile1_size = 1500;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  EXPECT_FALSE(cache.OverCommitted());

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 2000;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  EXPECT_TRUE(cache.OverCommitted());

  GraphId tile3_id(500, 1, 0);
  const size_t tile3_size = 100;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile3_size)}, tile3_size);

  EXPECT_TRUE(cache.OverCommitted());

  // With soft memory limit strategy there should not be any evictions here
  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  CheckGraphTile(cache.Get(tile3_id), tile3_id, tile3_size);
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
  EXPECT_TRUE(cache.Contains(tile3_id));

  cache.Trim();

  EXPECT_EQ(cache.Get(tile1_id), nullptr);
  EXPECT_EQ(cache.Get(tile2_id), nullptr);
  CheckGraphTile(cache.Get(tile3_id), tile3_id, tile3_size);
  EXPECT_FALSE(cache.Contains(tile1_id));
  EXPECT_FALSE(cache.Contains(tile2_id));
  EXPECT_TRUE(cache.Contains(tile3_id));
}

TEST(CacheLruSoft, InsertBecomeOvercommittedClear) {
  TileCacheLRU cache(2000, TileCacheLRU::MemoryLimitControl::SOFT);

  GraphId tile1_id(10, 1, 0);
  const size_t tile1_size = 1500;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  EXPECT_FALSE(cache.OverCommitted());

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 2000;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  EXPECT_TRUE(cache.OverCommitted());

  GraphId tile3_id(500, 1, 0);
  const size_t tile3_size = 100;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile3_size)}, tile3_size);

  EXPECT_TRUE(cache.OverCommitted());

  // With soft memory limit strategy there should not be any evictions here
  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  CheckGraphTile(cache.Get(tile3_id), tile3_id, tile3_size);
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
  EXPECT_TRUE(cache.Contains(tile3_id));

  cache.Clear();

  // Expecting clear to remove everything
  EXPECT_FALSE(cache.OverCommitted());

  EXPECT_EQ(cache.Get(tile1_id), nullptr);
  EXPECT_EQ(cache.Get(tile2_id), nullptr);
  EXPECT_EQ(cache.Get(tile3_id), nullptr);
  EXPECT_FALSE(cache.Contains(tile1_id));
  EXPECT_FALSE(cache.Contains(tile2_id));
  EXPECT_FALSE(cache.Contains(tile3_id));
}

TEST(CacheLruSoft, UndercommittedTrim) {
  TileCacheLRU cache(5000, TileCacheLRU::MemoryLimitControl::SOFT);

  GraphId tile1_id(10, 1, 0);
  const size_t tile1_size = 300;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  EXPECT_FALSE(cache.OverCommitted());

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 2000;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  EXPECT_FALSE(cache.OverCommitted());

  // With soft memory limit strategy there should not be any evictions here
  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));

  cache.Trim();

  EXPECT_FALSE(cache.OverCommitted());

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
}

TEST(CacheLruSoft, InsertWithEvictionBasic) {
  TileCacheLRU cache(500, TileCacheLRU::MemoryLimitControl::SOFT);

  GraphId tile1_id(1000, 1, 0);
  const size_t tile1_size = 200;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 250;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  GraphId tile3_id(1, 1, 0);
  const size_t tile3_size = 50;
  cache.Put(tile3_id, graph_tile_ptr{new TestGraphTile(tile3_id, tile3_size)}, tile3_size);

  GraphId tile4_id(400, 2, 0);
  const size_t tile4_size = 270;
  cache.Put(tile4_id, graph_tile_ptr{new TestGraphTile(tile4_id, tile4_size)}, tile4_size);

  EXPECT_TRUE(cache.OverCommitted());

  // Now we access an entry that would be evicted next
  // to promote its position in the LRU list and change eviction order
  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);

  // should evict tiles 2 and 3
  cache.Trim();

  EXPECT_FALSE(cache.OverCommitted());

  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_FALSE(cache.Contains(tile2_id));
  EXPECT_FALSE(cache.Contains(tile3_id));
  EXPECT_TRUE(cache.Contains(tile4_id));

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile4_id), tile4_id, tile4_size);
  EXPECT_EQ(cache.Get(tile2_id), nullptr);
  EXPECT_EQ(cache.Get(tile3_id), nullptr);
}

TEST(CacheLruSoft, TrimOnExactlyFullCache) {
  TileCacheLRU cache(100000, TileCacheLRU::MemoryLimitControl::SOFT);

  GraphId tile1_id(10, 1, 0);
  const size_t tile1_size = 60000;
  cache.Put(tile1_id, graph_tile_ptr{new TestGraphTile(tile1_id, tile1_size)}, tile1_size);

  EXPECT_FALSE(cache.OverCommitted());

  GraphId tile2_id(300, 2, 0);
  const size_t tile2_size = 40000;
  cache.Put(tile2_id, graph_tile_ptr{new TestGraphTile(tile2_id, tile2_size)}, tile2_size);

  EXPECT_FALSE(cache.OverCommitted());

  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));

  cache.Trim();

  // Not expecting any evictions if the cache does not cross the memory limit
  EXPECT_FALSE(cache.OverCommitted());
  EXPECT_TRUE(cache.Contains(tile1_id));
  EXPECT_TRUE(cache.Contains(tile2_id));
  CheckGraphTile(cache.Get(tile1_id), tile1_id, tile1_size);
  CheckGraphTile(cache.Get(tile2_id), tile2_id, tile2_size);
}

TEST(TileUrl, ConnectTimeout) {
  boost::property_tree::ptree pt;
  // a documentation address that never answers
  pt.put("tile_url", "http://192.0.2.1/{tilePath}");
  GraphReader reader(pt);

  const auto start = std::chrono::steady_clock::now();
  try {
    reader.GetGraphTile(GraphId(0, 2, 0));
  } catch (const std::runtime_error&) {}
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(10));
}

struct scoped_dir_cleanup_t {
  std::filesystem::path path;
  explicit scoped_dir_cleanup_t(std::filesystem::path p) : path(std::move(p)) {
    std::filesystem::remove_all(path);
  }
  ~scoped_dir_cleanup_t() {
    std::error_code ec;
    std::filesystem::remove_all(path, ec);
  }
};

class static_tile_getter_t : public tile_getter_t {
public:
  static_tile_getter_t(std::vector<char> body, size_t& requests)
      : body_(std::move(body)), requests_(requests) {
  }

  GET_response_t get(const std::string&, const uint64_t, const uint64_t) override {
    ++requests_;
    return {body_, status_code_t::SUCCESS, 200};
  }

  HEAD_response_t head(const std::string&, header_mask_t) override {
    return {};
  }

  bool gzipped() const override {
    return false;
  }

private:
  std::vector<char> body_;
  size_t& requests_;
};

std::vector<char> make_header_only_tile(const GraphId& tile_id, const uint32_t density) {
  GraphTileHeader header;
  header.set_graphid(tile_id);
  header.set_end_offset(sizeof(header));
  header.set_density(density);
  std::vector<char> tile(sizeof(header));
  std::memcpy(tile.data(), &header, sizeof(header));
  return tile;
}

TEST(TileUrl, CachesToTileUrlCacheNotTileDir) {
  scoped_dir_cleanup_t cache_cleanup{VALHALLA_BUILD_DIR "test/data/tile_url_cache_test"};
  const std::string utrecht_dir = VALHALLA_BUILD_DIR "test/data/utrecht_tiles";
  const GraphId tile_id(3196, 0, 0);

  boost::property_tree::ptree pt;
  pt.put("tile_dir", utrecht_dir);
  pt.put("tile_url", "http://tiles.invalid/{tilePath}");
  pt.put("tile_url_cache", cache_cleanup.path.string());

  size_t requests = 0;
  auto getter = std::make_unique<static_tile_getter_t>(make_header_only_tile(tile_id, 11), requests);
  GraphReader reader(pt, std::move(getter));

  EXPECT_TRUE(reader.tile_dir().empty());
  EXPECT_EQ(reader.tile_url_cache(), cache_cleanup.path.string());
  EXPECT_EQ(reader.GetTileSetLocation(), "http://tiles.invalid/{tilePath}");
  // Must not fall back to tile_dir even when tile_dir has the same GraphId
  EXPECT_FALSE(reader.DoesTileExist(tile_id));

  auto tile = reader.GetGraphTile(tile_id);
  ASSERT_NE(tile, nullptr);
  EXPECT_EQ(tile->header()->end_offset(), sizeof(GraphTileHeader));
  EXPECT_EQ(tile->header()->density(), 11);
  EXPECT_EQ(requests, 1u);

  EXPECT_TRUE(std::filesystem::exists(cache_cleanup.path / "id.txt"));
  EXPECT_TRUE(std::filesystem::exists(cache_cleanup.path / GraphTile::FileSuffix(tile_id)));
  EXPECT_FALSE(std::filesystem::exists(std::filesystem::path(utrecht_dir) / "id.txt"));

  // Evict in-memory cache and ensure disk lookups read from tile_url_cache without re-fetching
  reader.Clear();
  EXPECT_TRUE(reader.DoesTileExist(tile_id));
  const auto header = reader.GetGraphTileHeader(tile_id);
  ASSERT_TRUE(header.has_value());
  EXPECT_EQ(header->density(), 11);
  auto cached = reader.GetGraphTile(tile_id);
  ASSERT_NE(cached, nullptr);
  EXPECT_EQ(cached->header()->density(), 11);
  EXPECT_EQ(requests, 1u);
}

TEST(TileUrl, UrlWithoutCacheDoesNotWriteToTileDir) {
  scoped_dir_cleanup_t dir_cleanup{VALHALLA_BUILD_DIR "test/data/tile_url_unused_dir"};
  const GraphId tile_id(746, 2, 0);

  boost::property_tree::ptree pt;
  pt.put("tile_dir", dir_cleanup.path.string());
  pt.put("tile_url", "http://tiles.invalid/{tilePath}");

  size_t requests = 0;
  auto getter = std::make_unique<static_tile_getter_t>(make_header_only_tile(tile_id, 5), requests);
  GraphReader reader(pt, std::move(getter));

  EXPECT_TRUE(reader.tile_dir().empty());
  EXPECT_TRUE(reader.tile_url_cache().empty());
  auto tile = reader.GetGraphTile(tile_id);
  ASSERT_NE(tile, nullptr);
  EXPECT_EQ(tile->header()->density(), 5);
  EXPECT_EQ(requests, 1u);
  EXPECT_FALSE(std::filesystem::exists(dir_cleanup.path));

  reader.Clear();
  EXPECT_FALSE(reader.DoesTileExist(tile_id));
  // No disk cache exists, so header lookup must re-fetch from URL rather than reading tile_dir
  const auto header = reader.GetGraphTileHeader(tile_id);
  ASSERT_TRUE(header.has_value());
  EXPECT_EQ(header->density(), 5);
  EXPECT_EQ(requests, 2u);
}

TEST(TileUrl, ChangedUrlInCacheThrows) {
  scoped_dir_cleanup_t cache_cleanup{VALHALLA_BUILD_DIR "test/data/tile_url_changed_cache"};
  boost::property_tree::ptree pt;
  pt.put("tile_url", "http://tiles.invalid/{tilePath}");
  pt.put("tile_url_cache", cache_cleanup.path.string());

  size_t requests = 0;
  {
    auto getter = std::make_unique<static_tile_getter_t>(std::vector<char>{}, requests);
    GraphReader reader(pt, std::move(getter));
  }

  pt.put("tile_url", "http://other.invalid/{tilePath}");
  try {
    auto getter = std::make_unique<static_tile_getter_t>(std::vector<char>{}, requests);
    GraphReader reader(pt, std::move(getter));
    FAIL() << "Expected std::runtime_error for changed tile_url";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("mjolnir.tile_url_cache"), std::string::npos);
  }
}

TEST(TileUrl, TileExtractTakesPrecedenceOverTileUrl) {
  scoped_dir_cleanup_t cache_cleanup{VALHALLA_BUILD_DIR "test/data/tile_url_ignored_cache"};
  const std::string extract_path = VALHALLA_BUILD_DIR "test/data/utrecht_tiles/tiles.tar";

  boost::property_tree::ptree pt;
  pt.put("tile_extract", extract_path);
  pt.put("tile_url", "http://tiles.invalid/{tilePath}");
  pt.put("tile_url_cache", cache_cleanup.path.string());

  size_t requests = 0;
  auto getter = std::make_unique<static_tile_getter_t>(std::vector<char>{}, requests);
  GraphReader reader(pt, std::move(getter));

  EXPECT_TRUE(reader.tile_dir().empty());
  EXPECT_TRUE(reader.tile_url_cache().empty());
  EXPECT_EQ(reader.GetTileSetLocation(), extract_path);
  EXPECT_FALSE(std::filesystem::exists(cache_cleanup.path));
  ASSERT_NE(reader.GetGraphTile(GraphId(3196, 0, 0)), nullptr);
  EXPECT_EQ(requests, 0u);
}

TEST(TileUrl, TileUrlCacheWithoutTileUrlIsIgnored) {
  scoped_dir_cleanup_t cache_cleanup{VALHALLA_BUILD_DIR "test/data/tile_url_unused_cache"};
  const std::string utrecht_dir = VALHALLA_BUILD_DIR "test/data/utrecht_tiles";

  boost::property_tree::ptree pt;
  pt.put("tile_dir", utrecht_dir);
  pt.put("tile_url_cache", cache_cleanup.path.string());

  GraphReader reader(pt);
  EXPECT_EQ(reader.tile_dir(), utrecht_dir);
  EXPECT_TRUE(reader.tile_url_cache().empty());
  EXPECT_FALSE(std::filesystem::exists(cache_cleanup.path));
  EXPECT_TRUE(reader.DoesTileExist(GraphId(3196, 0, 0)));
}

} // namespace

int main(int argc, char* argv[]) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
