#include "../src/mjolnir/way_node_index.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <thread>
#include <vector>

using valhalla::mjolnir::WayNodeIndex;

namespace {

TEST(WayNodeIndex, RanksAreDenseInIdOrder) {
  // ids spread across words and rank blocks, added out of order
  const std::vector<uint64_t> ids = {5000, 3, 64, 0, 63, 511, 512, 513, 4095, 4096};
  WayNodeIndex index(5000);
  index.reserve_all();
  index.allocate();
  for (auto it = ids.rbegin(); it != ids.rend(); ++it) {
    index.add(*it);
  }
  index.finalize();

  EXPECT_EQ(index.size(), ids.size());
  const std::vector<uint64_t> sorted = {0, 3, 63, 64, 511, 512, 513, 4095, 4096, 5000};
  for (size_t rank = 0; rank < sorted.size(); ++rank) {
    EXPECT_TRUE(index.contains(sorted[rank]));
    EXPECT_EQ(index.rank(sorted[rank]), rank) << "id " << sorted[rank];
  }
  for (uint64_t id : {1, 2, 65, 510, 4097, 4999}) {
    EXPECT_FALSE(index.contains(id)) << "id " << id;
  }
  // past the largest id the index was sized for
  EXPECT_FALSE(index.contains(5001));
  EXPECT_FALSE(index.contains(uint64_t(1) << 40));
}

TEST(WayNodeIndex, SecondReferenceMarksShared) {
  WayNodeIndex index(100);
  index.reserve_all();
  index.allocate();
  index.add(7);
  index.add(9);
  index.add(9);
  index.add(9);
  index.finalize();

  EXPECT_FALSE(index.shared(7));
  EXPECT_TRUE(index.shared(9));
  EXPECT_FALSE(index.shared(8));
  EXPECT_EQ(index.size(), 2);
  EXPECT_EQ(index.rank(9), 1);
}

TEST(WayNodeIndex, ConcurrentAddsMatchSerial) {
  const uint64_t max_id = 1 << 20;
  WayNodeIndex serial(max_id);
  WayNodeIndex concurrent(max_id);
  serial.reserve_all();
  serial.allocate();
  concurrent.reserve_all();
  concurrent.allocate();
  auto id_of = [](uint64_t i) { return (i * 2654435761u) % (1 << 20); };
  const uint64_t count = 1 << 18;
  for (uint64_t i = 0; i < count; ++i) {
    serial.add(id_of(i));
  }
  std::vector<std::thread> threads;
  for (uint64_t t = 0; t < 4; ++t) {
    threads.emplace_back([&, t]() {
      for (uint64_t i = t; i < count; i += 4) {
        concurrent.add(id_of(i));
      }
    });
  }
  for (auto& thread : threads) {
    thread.join();
  }
  serial.finalize();
  concurrent.finalize();

  ASSERT_EQ(serial.size(), concurrent.size());
  for (uint64_t id = 0; id <= max_id; ++id) {
    ASSERT_EQ(serial.contains(id), concurrent.contains(id));
    ASSERT_EQ(serial.shared(id), concurrent.shared(id));
  }
}

TEST(WayNodeIndex, LargeIdsRankAfterTheOthers) {
  const uint64_t large = WayNodeIndex::kMaxDenseId;
  WayNodeIndex index(5);
  index.reserve_all();
  index.allocate();
  for (uint64_t id : {UINT64_MAX, uint64_t(5), large, UINT64_MAX - 1, uint64_t(1), large}) {
    index.add(id);
  }
  index.finalize();

  EXPECT_EQ(index.size(), 5);
  EXPECT_EQ(index.rank(1), 0);
  EXPECT_EQ(index.rank(5), 1);
  EXPECT_EQ(index.rank(large), 2);
  EXPECT_EQ(index.rank(UINT64_MAX - 1), 3);
  EXPECT_EQ(index.rank(UINT64_MAX), 4);
  EXPECT_TRUE(index.contains(UINT64_MAX));
  EXPECT_FALSE(index.contains(large + 1));
  EXPECT_TRUE(index.shared(large));
  EXPECT_FALSE(index.shared(UINT64_MAX));
}

TEST(WayNodeIndex, OnlyReservedBlocksTakeMemory) {
  // ids as spread as in a small extract: a few close to zero, a few close to today's largest
  const std::vector<uint64_t> ids = {3, 700, 13999999000, 14000000000, 14000000001};
  WayNodeIndex index(ids.back());
  for (uint64_t id : ids) {
    index.reserve(id);
  }
  index.allocate();
  for (uint64_t id : ids) {
    index.add(id);
  }
  index.finalize();

  // the block directory, plus bits for 4 blocks of 512 ids rather than for 14 billion ids
  EXPECT_LT(index.bytes(), 120u << 20);
  for (size_t rank = 0; rank < ids.size(); ++rank) {
    EXPECT_TRUE(index.contains(ids[rank]));
    EXPECT_EQ(index.rank(ids[rank]), rank);
  }
  EXPECT_FALSE(index.contains(701));
  EXPECT_FALSE(index.contains(7000000000));
}

} // namespace
