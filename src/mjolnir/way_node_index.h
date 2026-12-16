#pragma once

#include <atomic>
#include <bit>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace valhalla {
namespace mjolnir {

/**
 * The set of OSM node ids that the kept ways reference, with two bits per possible id: whether
 * any way node references it, and whether more than one does. A referenced id also has a dense
 * rank, its position among the referenced ids in increasing order, so the data of each referenced
 * node can live in an array of exactly that many entries, filled while the node stream comes past
 * in id order and read back by way node in way order.
 *
 * It replaces sorting the way nodes by node id and back, which at planet scale means moving
 * ~110 GiB twice; the bits take 2 * (max id) / 8 bytes, ~3.5 GB for today's planet.
 *
 * Fill it with add(), then call finalize() once before asking for ranks.
 */
class WayNodeIndex {
public:
  // Ids past this would need more than 8 GiB per bit set, a sign of negative or synthetic ids
  static constexpr uint64_t kMaxSupportedId = uint64_t(1) << 36;

  explicit WayNodeIndex(uint64_t max_id) {
    if (max_id >= kMaxSupportedId) {
      throw std::runtime_error("OSM node id " + std::to_string(max_id) +
                               " is too large to index way nodes");
    }
    const size_t words = (max_id >> 6) + 1;
    referenced_.assign(words, 0);
    shared_.assign(words, 0);
  }

  /**
   * Records one way node referencing the id; a second reference marks it as shared. Safe to call
   * from several threads at once, as each bit is set atomically.
   */
  void add(uint64_t id) {
    const uint64_t bit = uint64_t(1) << (id & 63);
    std::atomic_ref<uint64_t> word(referenced_[id >> 6]);
    if (word.fetch_or(bit, std::memory_order_relaxed) & bit) {
      std::atomic_ref<uint64_t>(shared_[id >> 6]).fetch_or(bit, std::memory_order_relaxed);
    }
  }

  /**
   * Builds the rank directory: the count of referenced ids before every block of kBlockWords
   * words, so rank() only has to count bits within one block.
   */
  void finalize() {
    block_ranks_.resize(referenced_.size() / kBlockWords + 1);
    uint64_t count = 0;
    for (size_t w = 0; w < referenced_.size(); ++w) {
      if (w % kBlockWords == 0) {
        block_ranks_[w / kBlockWords] = count;
      }
      count += std::popcount(referenced_[w]);
    }
    size_ = count;
  }

  bool contains(uint64_t id) const {
    return (id >> 6) < referenced_.size() && (referenced_[id >> 6] >> (id & 63)) & 1;
  }

  bool shared(uint64_t id) const {
    return (id >> 6) < shared_.size() && (shared_[id >> 6] >> (id & 63)) & 1;
  }

  /**
   * The number of referenced ids smaller than this one, valid only for an id it contains.
   */
  uint64_t rank(uint64_t id) const {
    const size_t word = id >> 6;
    uint64_t count = block_ranks_[word / kBlockWords];
    for (size_t w = word - word % kBlockWords; w < word; ++w) {
      count += std::popcount(referenced_[w]);
    }
    return count + std::popcount(referenced_[word] & ((uint64_t(1) << (id & 63)) - 1));
  }

  // The number of distinct referenced ids
  uint64_t size() const {
    return size_;
  }

private:
  static constexpr size_t kBlockWords = 8;

  std::vector<uint64_t> referenced_;
  std::vector<uint64_t> shared_;
  std::vector<uint64_t> block_ranks_;
  uint64_t size_ = 0;
};

} // namespace mjolnir
} // namespace valhalla
