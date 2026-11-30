#include "src/skadi/lru_cache.h"

#include <gtest/gtest.h>

#include <atomic>
#include <random>
#include <thread>
#include <vector>

using tag_cache = valhalla::skadi::lru_cache<uint32_t>;
using tag_value = std::shared_ptr<const uint32_t>;

namespace {

constexpr size_t kBytes = 1000;

// a value holding `tag` that frees itself into `freed`
tag_value make_value(uint32_t tag, std::atomic<int>* freed = nullptr) {
  return std::shared_ptr<const uint32_t>(new uint32_t(tag), [freed](const uint32_t* p) {
    if (freed)
      ++*freed;
    delete p;
  });
}

uint32_t tag_of(const tag_value& v) {
  return *v;
}

TEST(LruCache, FindAfterInsert) {
  tag_cache cache(10 * kBytes);
  EXPECT_EQ(cache.find(1), nullptr);
  auto a = cache.insert(1, make_value(1), kBytes);
  EXPECT_EQ(cache.find(1).get(), a.get());
}

TEST(LruCache, SecondInsertKeepsFirst) {
  tag_cache cache(10 * kBytes);
  auto first = cache.insert(1, make_value(1), kBytes);
  EXPECT_EQ(cache.insert(1, make_value(2), kBytes).get(), first.get());
  EXPECT_EQ(tag_of(cache.find(1)), 1u);
}

TEST(LruCache, LeastRecentlyUsedIsEvicted) {
  tag_cache cache(3 * kBytes);
  for (uint32_t k = 1; k <= 3; ++k)
    cache.insert(k, make_value(k), kBytes);
  cache.find(1);
  cache.insert(4, make_value(4), kBytes);
  for (uint32_t k : {1, 3, 4})
    EXPECT_NE(cache.find(k), nullptr) << k;
  EXPECT_EQ(cache.find(2), nullptr);
}

TEST(LruCache, HeldValueSurvivesEviction) {
  tag_cache cache(kBytes);
  std::atomic<int> freed{0};
  auto held = cache.insert(1, make_value(1, &freed), kBytes);
  cache.insert(2, make_value(2), kBytes);
  EXPECT_EQ(cache.find(1), nullptr);
  EXPECT_EQ(freed, 0);
  EXPECT_EQ(tag_of(held), 1u);
  held.reset();
  EXPECT_EQ(freed, 1);
}

TEST(LruCache, OversizedValueIsReturnedButNotCached) {
  tag_cache cache(kBytes);
  EXPECT_EQ(tag_of(cache.insert(1, make_value(1), 2 * kBytes)), 1u);
  EXPECT_EQ(cache.find(1), nullptr);
}

TEST(LruCache, ThreadStress) {
  constexpr size_t kSlots = 50;
  tag_cache cache(kSlots * kBytes);
  std::atomic<bool> bad{false};
  std::vector<std::thread> threads;
  for (int t = 0; t < 32; ++t) {
    threads.emplace_back([&, t] {
      std::mt19937 rng(t);
      std::vector<tag_value> held;
      for (int i = 0; i < 20000; ++i) {
        const uint32_t k = rng() % 200;
        auto v = cache.find(k);
        if (!v)
          v = cache.insert(k, make_value(k), kBytes);
        if (tag_of(v) != k)
          bad = true;
        if (rng() % 8 == 0)
          held.push_back(v);
        if (held.size() > 4)
          held.erase(held.begin());
      }
    });
  }
  for (auto& t : threads)
    t.join();
  EXPECT_FALSE(bad);
  // every key was inserted many times, so the byte accounting must leave exactly kSlots cached
  size_t cached = 0;
  for (uint32_t k = 0; k < 200; ++k)
    cached += cache.find(k) != nullptr;
  EXPECT_EQ(cached, kSlots);
}

} // namespace

int main(int argc, char* argv[]) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
