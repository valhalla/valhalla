#pragma once

#include <algorithm>
#include <atomic>
#include <bit>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <vector>

namespace valhalla {
namespace mjolnir {

/**
 * The set of OSM node ids that the kept ways reference, with two bits per possible id: whether
 * any way node references it, and whether more than one does. A referenced id also has a dense
 * rank, its position among the referenced ids in increasing order, so the data of each referenced
 * node can live in an array of exactly that many entries, filled while the node stream comes past
 * and read back by way node in way order.
 *
 * It replaces sorting the way nodes by node id and back, which at planet scale means moving
 * ~110 GiB twice.
 *
 * The ids are split into blocks of kBlockIds, and only the blocks holding a referenced id get bits,
 * so the memory follows the number of referenced nodes rather than the largest id: OSM ids are
 * global, so even a small extract has ids close to the planet's largest. Ids from kMaxDenseId up,
 * which real OSM data does not have but synthetic or negative ones do, are kept in a sorted list
 * instead and ranked after all the others.
 *
 * Fill it in passes: reserve() every id (or reserve_all()), allocate(), add() every id, then
 * finalize() once before asking for ranks.
 */
class WayNodeIndex {
public:
  // Ids past this would need a block directory of more than 512 MiB
  static constexpr uint64_t kMaxDenseId = uint64_t(1) << 36;

  // max_id is the largest id below kMaxDenseId that will be added, which sizes the block directory
  explicit WayNodeIndex(uint64_t max_id)
      : directory_((std::min(max_id, kMaxDenseId - 1) >> kBlockShift) + 1, 0) {
  }

  // Marks the block of the id as needing bits. Safe to call from several threads at once.
  void reserve(uint64_t id) {
    if (id < kMaxDenseId) {
      std::atomic_ref<uint32_t>(directory_[id >> kBlockShift]).store(1, std::memory_order_relaxed);
    }
  }

  // Marks every block as needing bits, for ids that are dense anyway
  void reserve_all() {
    std::fill(directory_.begin(), directory_.end(), 1);
  }

  // Gives each reserved block its bits
  void allocate() {
    uint32_t blocks = 0;
    for (auto& entry : directory_) {
      entry = entry ? blocks++ : kNoBlock;
    }
    referenced_.assign(size_t(blocks) * kBlockWords, 0);
    shared_.assign(size_t(blocks) * kBlockWords, 0);
    block_ranks_.resize(blocks);
  }

  /**
   * Records one way node referencing the id, whose block must have been reserved; a second
   * reference marks it as shared. Safe to call from several threads at once, as each bit is set
   * atomically and the list of large ids is locked.
   */
  void add(uint64_t id) {
    if (id >= kMaxDenseId) {
      std::lock_guard<std::mutex> lock(*large_ids_mutex_);
      large_ids_.push_back(id);
      return;
    }
    const size_t word = word_of(id);
    if (word == kNoWord) {
      throw std::logic_error("WayNodeIndex: id added to a block that was not reserved");
    }
    const uint64_t bit = uint64_t(1) << (id & 63);
    if (std::atomic_ref<uint64_t>(referenced_[word]).fetch_or(bit, std::memory_order_relaxed) & bit) {
      std::atomic_ref<uint64_t>(shared_[word]).fetch_or(bit, std::memory_order_relaxed);
    }
  }

  /**
   * Counts the referenced ids before every block, so rank() only has to count bits within one
   * block. Large ids are sorted, and those seen more than once marked as shared.
   */
  void finalize() {
    uint64_t count = 0;
    for (size_t block = 0; block < block_ranks_.size(); ++block) {
      block_ranks_[block] = count;
      for (size_t w = 0; w < kBlockWords; ++w) {
        count += std::popcount(referenced_[block * kBlockWords + w]);
      }
    }
    dense_size_ = count;

    std::sort(large_ids_.begin(), large_ids_.end());
    for (size_t i = 1; i < large_ids_.size(); ++i) {
      if (large_ids_[i] == large_ids_[i - 1]) {
        shared_large_ids_.push_back(large_ids_[i]);
      }
    }
    large_ids_.erase(std::unique(large_ids_.begin(), large_ids_.end()), large_ids_.end());
    shared_large_ids_.erase(std::unique(shared_large_ids_.begin(), shared_large_ids_.end()),
                            shared_large_ids_.end());
  }

  bool contains(uint64_t id) const {
    if (id >= kMaxDenseId) {
      return std::binary_search(large_ids_.begin(), large_ids_.end(), id);
    }
    const size_t word = word_of(id);
    return word != kNoWord && (referenced_[word] >> (id & 63)) & 1;
  }

  bool shared(uint64_t id) const {
    if (id >= kMaxDenseId) {
      return std::binary_search(shared_large_ids_.begin(), shared_large_ids_.end(), id);
    }
    const size_t word = word_of(id);
    return word != kNoWord && (shared_[word] >> (id & 63)) & 1;
  }

  /**
   * The number of referenced ids smaller than this one, valid only for an id it contains.
   */
  uint64_t rank(uint64_t id) const {
    if (id >= kMaxDenseId) {
      return dense_size_ +
             (std::lower_bound(large_ids_.begin(), large_ids_.end(), id) - large_ids_.begin());
    }
    const size_t block = directory_[id >> kBlockShift];
    const size_t word = word_of(id);
    uint64_t count = block_ranks_[block];
    for (size_t w = block * kBlockWords; w < word; ++w) {
      count += std::popcount(referenced_[w]);
    }
    return count + std::popcount(referenced_[word] & ((uint64_t(1) << (id & 63)) - 1));
  }

  // The number of distinct referenced ids
  uint64_t size() const {
    return dense_size_ + large_ids_.size();
  }

  // The memory the index holds, in bytes
  size_t bytes() const {
    return directory_.size() * sizeof(uint32_t) +
           (referenced_.size() + shared_.size() + block_ranks_.size()) * sizeof(uint64_t) +
           (large_ids_.size() + shared_large_ids_.size()) * sizeof(uint64_t);
  }

private:
  static constexpr size_t kBlockShift = 9;
  static constexpr size_t kBlockIds = size_t(1) << kBlockShift;
  static constexpr size_t kBlockWords = kBlockIds / 64;
  static constexpr uint32_t kNoBlock = UINT32_MAX;
  static constexpr size_t kNoWord = SIZE_MAX;

  // The word holding the id's bits, or kNoWord if its block has none
  size_t word_of(uint64_t id) const {
    const size_t entry = id >> kBlockShift;
    if (entry >= directory_.size() || directory_[entry] == kNoBlock) {
      return kNoWord;
    }
    return size_t(directory_[entry]) * kBlockWords + ((id >> 6) & (kBlockWords - 1));
  }

  // Per block of ids: before allocate(), whether it was reserved; after, its index or kNoBlock
  std::vector<uint32_t> directory_;
  std::vector<uint64_t> referenced_;
  std::vector<uint64_t> shared_;
  std::vector<uint64_t> block_ranks_;
  uint64_t dense_size_ = 0;
  std::vector<uint64_t> large_ids_;
  std::vector<uint64_t> shared_large_ids_;
  // Behind a pointer so the index can still be moved
  std::unique_ptr<std::mutex> large_ids_mutex_ = std::make_unique<std::mutex>();
};

} // namespace mjolnir
} // namespace valhalla
