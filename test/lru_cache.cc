#include "src/skadi/lru_cache.h"

#include <gtest/gtest.h>

#include <atomic>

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

} // namespace

TEST(LruCache, LeastRecentlyUsedIsEvicted) {
  tag_cache cache(3 * kBytes);
  std::atomic<int> freed{0};
  cache.insert(1, make_value(1), kBytes);
  auto held = cache.insert(2, make_value(2, &freed), kBytes);
  cache.insert(3, make_value(3), kBytes);
  cache.find(1);
  cache.insert(4, make_value(4), kBytes);
  for (uint32_t k : {1, 3, 4})
    EXPECT_NE(cache.find(k), nullptr) << k;
  EXPECT_EQ(cache.find(2), nullptr);
  EXPECT_EQ(freed, 0);
  EXPECT_EQ(tag_of(held), 2u);
  held.reset();
  EXPECT_EQ(freed, 1);
}

TEST(LruCache, OversizedValue) {
  tag_cache cache(kBytes);
  EXPECT_EQ(tag_of(cache.insert(1, make_value(1), 2 * kBytes)), 1u);
  EXPECT_EQ(cache.find(1), nullptr);
}

int main(int argc, char* argv[]) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
