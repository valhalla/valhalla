#pragma once

#include <cstddef>
#include <cstdint>
#include <list>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace valhalla {
namespace skadi {

// Thread-safe LRU cache under a byte budget; an evicted value lives while it's held.
// No single-flight: threads build different graph tiles, so they rarely miss one tile at once.
template <typename T> class lru_cache {
public:
  explicit lru_cache(size_t budget_bytes) : budget_(budget_bytes) {
  }
  lru_cache(const lru_cache&) = delete;
  lru_cache& operator=(const lru_cache&) = delete;

  // null on a miss
  std::shared_ptr<const T> find(uint64_t key) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = entries_.find(key);
    if (it == entries_.end()) {
      return nullptr;
    }
    lru_.splice(lru_.begin(), lru_, it->second.lru);
    return it->second.value;
  }

  // Returns the cached value: `value`, or the one another thread inserted first. A value over the
  // budget is returned but not cached.
  std::shared_ptr<const T> insert(uint64_t key, std::shared_ptr<const T> value, size_t size) {
    if (size > budget_) {
      return value;
    }
    // freed after the lock is released
    std::vector<std::shared_ptr<const T>> evicted;
    std::lock_guard<std::mutex> lock(mutex_);
    if (auto it = entries_.find(key); it != entries_.end()) {
      lru_.splice(lru_.begin(), lru_, it->second.lru);
      return it->second.value;
    }
    lru_.push_front(key);
    entries_.emplace(key, entry{value, lru_.begin(), size});
    size_ += size;
    // the new entry fits on its own and is at the front, so it's never the victim
    while (size_ > budget_) {
      auto victim = entries_.find(lru_.back());
      size_ -= victim->second.size;
      evicted.push_back(std::move(victim->second.value));
      entries_.erase(victim);
      lru_.pop_back();
    }
    return value;
  }

private:
  struct entry {
    std::shared_ptr<const T> value;
    std::list<uint64_t>::iterator lru;
    size_t size = 0;
  };

  const size_t budget_;
  std::mutex mutex_;
  std::unordered_map<uint64_t, entry> entries_;
  // most recently used first
  std::list<uint64_t> lru_;
  size_t size_ = 0;
};

} // namespace skadi
} // namespace valhalla
