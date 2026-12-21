#pragma once

#include <valhalla/baldr/graphid.h>
#include <valhalla/baldr/graphtile.h>

#include <array>
#include <memory>
#include <unordered_map>
#include <vector>

// handy macro for shifting the 7bit path index value so that it can be or'd with the tile/level id
#define SHIFT_path_id(x) (static_cast<uint32_t>(x) << 25u)

namespace valhalla {
namespace thor {

// Edge label status
enum class EdgeSet : uint8_t {
  kUnreachedOrReset = 0, // Unreached - not yet encountered in search _or_ encountered but
                         // reset due to encountering a complex restriction:
                         // https://github.com/valhalla/valhalla/issues/2103
  kPermanent = 1,        // Permanent - shortest path to this edge has been found
  kTemporary = 2,        // Temporary - edge has been encountered but there could
                         //   still be a shorter path to this edge. This edge will
                         //   be "adjacent" to an edge that is permanently labeled.
  kSkipped = 3           // Skipped - edge has been encountered but was thrown out
                         // of consideration.
};

// Store the edge label status and its index in the EdgeLabels list
struct EdgeStatusInfo {
  uint32_t index_ : 28;
  uint32_t set_ : 4;

  EdgeStatusInfo() : index_(0), set_(0) {
  }

  EdgeStatusInfo(const EdgeSet set, const uint32_t index)
      : index_(index), set_(static_cast<uint32_t>(set)) {
  }

  uint32_t index() const {
    return index_;
  }

  EdgeSet set() const {
    return static_cast<EdgeSet>(set_);
  }
};

/**
 * Status info for the directed edges of one tile. It is stored in fixed size blocks
 * that are allocated on first access, so a search only takes memory for the parts
 * of a tile it reaches.
 */
class EdgeStatusTile {
public:
  // id == edge_count is valid too, since EdgeMetadata steps one past a node's last edge
  explicit EdgeStatusTile(const uint32_t edge_count) : blocks_((edge_count >> kBlockBits) + 1) {
  }

  /**
   * Get the status info of a directed edge, allocating its block if needed.
   * Blocks never move, so the reference stays valid until the EdgeStatus is cleared.
   * @param   id  Id of the directed edge within the tile.
   * @return  Returns a reference to the edge status info.
   */
  EdgeStatusInfo& operator[](const uint32_t id) {
    auto& block = blocks_[id >> kBlockBits];
    if (!block) {
      block = std::make_unique<Block>();
    }
    return (*block)[id & kBlockMask];
  }

  /**
   * Get the status info of a directed edge without allocating.
   * @param   id  Id of the directed edge within the tile.
   * @return  Returns the edge status info.
   */
  EdgeStatusInfo Get(const uint32_t id) const {
    const auto& block = blocks_[id >> kBlockBits];
    return block ? (*block)[id & kBlockMask] : EdgeStatusInfo();
  }

private:
  // 1024 4-byte entries, one 4 KiB page
  static constexpr uint32_t kBlockBits = 10;
  static constexpr uint32_t kBlockMask = (1u << kBlockBits) - 1;
  using Block = std::array<EdgeStatusInfo, 1u << kBlockBits>;

  std::vector<std::unique_ptr<Block>> blocks_;
};

/**
 * Class to define / lookup the status and index of an edge in the edge label
 * list during shortest path algorithms. This method stores status info for
 * edges per tile. Path algorithms expanding a node can look up its tile once
 * with GetTile and index the node's edges in it. This reduces the number of
 * map lookups.
 */
class EdgeStatus {
public:
  /**
   * Default constructor.
   */
  EdgeStatus() = default;

  // unordered_map declares a copy constructor even for move-only values, so
  // delete it to make containers of EdgeStatus move instead
  EdgeStatus(const EdgeStatus&) = delete;
  EdgeStatus& operator=(const EdgeStatus&) = delete;
  EdgeStatus(EdgeStatus&&) = default;
  EdgeStatus& operator=(EdgeStatus&&) = default;

  /**
   * Clear the EdgeStatusInfo arrays and the edge status map.
   */
  void clear() {
    edgestatus_.clear();
  }

  /**
   * Set the status of a directed edge given its GraphId.
   * @param  edgeid      GraphId of the directed edge to set.
   * @param  set         Label set for this directed edge.
   * @param  index       Index of the edge label.
   * @param  tile        Graph tile of the directed edge.
   * @param  path_id     Identifies which path the edge status belongs to when tracking multiple paths
   *                     valid ids are from 0 to 127 (since we only have 7 bits free)
   */
  void Set(const baldr::GraphId& edgeid,
           const EdgeSet set,
           const uint32_t index,
           const baldr::graph_tile_ptr& tile,
           const uint8_t path_id = 0) {
    GetTile(edgeid, tile, path_id)[edgeid.id()] = {set, index};
  }

  /**
   * Update the status (set) of a directed edge given its GraphId.
   * This method assumes that the edge id has already been encountered.
   * @param  edgeid      GraphId of the directed edge to set.
   * @param  set         Label set for this directed edge.
   * @param  path_id     Identifies which path the edge status belongs to when tracking multiple paths
   *                     valid ids are from 0 to 127 (since we only have 7 bits free)
   */
  void Update(const baldr::GraphId& edgeid, const EdgeSet set, const uint8_t path_id = 0) {
    assert(path_id <= baldr::kMaxMultiPathId);
    const auto p = edgestatus_.find(edgeid.tile_value() | SHIFT_path_id(path_id));
    if (p != edgestatus_.end()) {
      p->second[edgeid.id()].set_ = static_cast<uint32_t>(set);
    } else {
      throw std::runtime_error("EdgeStatus Update on edge not previously set");
    }
  }

  /**
   * Get the status info of a directed edge given its GraphId.
   * @param   edgeid     GraphId of the directed edge.
   * @param  path_id     Identifies which path the edge status belongs to when tracking multiple paths
   *                     valid ids are from 0 to 127 (since we only have 7 bits free)
   * @return  Returns edge status info.
   */
  EdgeStatusInfo Get(const baldr::GraphId& edgeid, const uint8_t path_id = 0) const {
    assert(path_id <= baldr::kMaxMultiPathId);
    const auto p = edgestatus_.find(edgeid.tile_value() | SHIFT_path_id(path_id));
    return (p == edgestatus_.end()) ? EdgeStatusInfo() : p->second.Get(edgeid.id());
  }

  /**
   * Get a pointer to the edge status info of a directed edge.
   * @param   edgeid     GraphId of the directed edge.
   * @param   tile       Graph tile of the directed edge.
   * @param  path_id     Identifies which path the edge status belongs to when tracking multiple paths
   *                     valid ids are from 0 to 127 (since we only have 7 bits free)
   * @return  Returns a pointer to edge status info for this edge.
   */
  EdgeStatusInfo*
  GetPtr(const baldr::GraphId& edgeid, const baldr::graph_tile_ptr& tile, const uint8_t path_id = 0) {
    return &GetTile(edgeid, tile, path_id)[edgeid.id()];
  }

  /**
   * Get the edge status info of all directed edges in the tile of a directed edge.
   * The reference stays valid until the EdgeStatus is cleared.
   * @param   edgeid     GraphId of a directed edge in the tile.
   * @param   tile       Graph tile of the directed edge.
   * @param  path_id     Identifies which path the edge status belongs to when tracking multiple paths
   *                     valid ids are from 0 to 127 (since we only have 7 bits free)
   * @return  Returns the edge status info of the tile.
   */
  EdgeStatusTile& GetTile(const baldr::GraphId& edgeid,
                          const baldr::graph_tile_ptr& tile,
                          const uint8_t path_id = 0) {
    assert(path_id <= baldr::kMaxMultiPathId);
    const uint32_t key = edgeid.tile_value() | SHIFT_path_id(path_id);
    auto p = edgestatus_.find(key);
    if (p == edgestatus_.end()) {
      p = edgestatus_.emplace(key, EdgeStatusTile(tile->header()->directededgecount())).first;
    }
    return p->second;
  }

private:
  // Edge status - keys are the tile Ids (level and tile Id) and the
  // values are the edge status info of the tile's directed edges.
  std::unordered_map<uint32_t, EdgeStatusTile> edgestatus_;
};

} // namespace thor
} // namespace valhalla
