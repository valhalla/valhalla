#include "baldr/tilehierarchy.h"
#include "baldr/graphtileheader.h"
#include "midgard/util.h"
#include "midgard/vector2.h"

#include <algorithm>
#include <cassert>
#include <iterator>
#include <stdexcept>

using namespace valhalla::midgard;

namespace valhalla {
namespace baldr {

const std::vector<TileLevel>& TileHierarchy::levels() {
  // Static tile levels
  static const std::vector<TileLevel> levels_ = {

      TileLevel{0, stringToRoadClass("Primary"), "highway",
                midgard::Tiles<midgard::PointLL>{{{-180, -90}, {180, 90}},
                                                 4,
                                                 static_cast<unsigned short>(kBinsDim)}},

      TileLevel{1, stringToRoadClass("Tertiary"), "arterial",
                midgard::Tiles<midgard::PointLL>{{{-180, -90}, {180, 90}},
                                                 1,
                                                 static_cast<unsigned short>(kBinsDim)}},

      TileLevel{2, stringToRoadClass("ServiceOther"), "local",
                midgard::Tiles<midgard::PointLL>{{{-180, -90}, {180, 90}},
                                                 .25,
                                                 static_cast<unsigned short>(kBinsDim)}},
  };

  return levels_;
}

const TileLevel& TileHierarchy::GetTransitLevel() {
  // Should we make a class lower than service other for transit?
  static const TileLevel transit_level_ =
      {3, stringToRoadClass("ServiceOther"), "transit",
       midgard::Tiles<midgard::PointLL>{{{-180, -90}, {180, 90}},
                                        .25,
                                        static_cast<unsigned short>(kBinsDim)}};

  return transit_level_;
}

midgard::AABB2<midgard::PointLL> TileHierarchy::GetGraphIdBoundingBox(const GraphId& id) {
  assert(id.is_valid());
  auto const& tileLevel = levels().at(id.level());
  return tileLevel.tiles.TileBounds(id.tileid());
}

// Returns the GraphId of the requested tile based on a lat,lng and a level.
// If the level is not supported an invalid id will be returned.
GraphId TileHierarchy::GetGraphId(const midgard::PointLL& pointll, const uint8_t level) {
  GraphId id;
  if (level < levels().size()) {
    auto tile_id = levels()[level].tiles.TileId(pointll);
    if (tile_id >= 0) {
      id = {static_cast<uint32_t>(tile_id), level, 0};
    }
  }
  return id;
}

// Gets the hierarchy level given the road class.
uint8_t TileHierarchy::get_level(const RoadClass roadclass) {
  if (roadclass <= levels()[0].importance) {
    return 0;
  } else if (roadclass <= levels()[1].importance) {
    return 1;
  } else {
    return 2;
  }
}

// Get the max hierarchy level.
uint8_t TileHierarchy::get_max_level() {
  return GetTransitLevel().level;
}

// Returns all the GraphIds of the tiles which intersect the given bounding
// box at that level.
std::vector<GraphId> TileHierarchy::GetGraphIds(const midgard::AABB2<midgard::PointLL>& bbox,
                                                const uint8_t level) {
  std::vector<GraphId> ids;
  if (level <= GetTransitLevel().level) {
    auto tile_ids = get_tiling(level).TileList(bbox);
    ids.reserve(tile_ids.size());

    for (auto tile_id : tile_ids) {
      ids.emplace_back(tile_id, level, 0);
    }
  }
  return ids;
}

std::vector<GraphId> TileHierarchy::GetGraphIds(std::vector<midgard::PointLL> ring,
                                                const uint8_t level) {
  if (ring.size() < 3) {
    throw std::invalid_argument("Ring must have at least 3 coordinates");
  }
  if (ring.front() != ring.back()) {
    ring.push_back(ring.front());
  }

  const auto& tiles = get_tiling(level);

  // tiles crossed by the ring
  auto intersected = tiles.Intersect(ring);
  std::vector<GraphId> result;
  std::vector<int32_t> boundary_tiles;
  boundary_tiles.reserve(intersected.size());
  result.reserve(intersected.size());
  for (const auto& [tile_id, bins] : intersected) {
    boundary_tiles.push_back(tile_id);
    result.emplace_back(static_cast<uint32_t>(tile_id), level, 0);
  }
  if (boundary_tiles.empty()) {
    return result;
  }

  // walk the boundary tiles row by row and fill the gaps which are inside the ring
  std::sort(boundary_tiles.begin(), boundary_tiles.end());
  auto curr_row = boundary_tiles.front() / tiles.ncolumns();
  for (auto curr_tile = boundary_tiles.begin(); std::next(curr_tile) != boundary_tiles.end();
       ++curr_tile) {
    const auto next_tile = *std::next(curr_tile);

    // we're about to move to the next row
    if (const auto next_row = next_tile / tiles.ncolumns(); next_row > curr_row) {
      curr_row = next_row;
      continue;
    }

    const auto col_distance = (next_tile % tiles.ncolumns()) - (*curr_tile % tiles.ncolumns());
    if (col_distance == 1) {
      continue;
    }
    // a gap doesn't touch the ring, so it's either completely inside or outside (e.g. U shapes)
    if (!point_in_poly(tiles.Center(*curr_tile + col_distance / 2), ring)) {
      continue;
    }
    for (int32_t add_col = 1; add_col < col_distance; ++add_col) {
      result.emplace_back(static_cast<uint32_t>(*curr_tile + add_col), level, 0);
    }
  }

  return result;
}

// Returns all the GraphIds of the tiles which intersect the given bounding
// box at any level.
std::vector<GraphId> TileHierarchy::GetGraphIds(const midgard::AABB2<midgard::PointLL>& bbox) {
  std::vector<GraphId> ids;
  for (const auto& entry : levels()) {
    auto level_ids = GetGraphIds(bbox, entry.level);
    ids.reserve(ids.size() + level_ids.size());
    ids.insert(ids.end(), level_ids.begin(), level_ids.end());
  }
  return ids;
}

/**
 * Get the tiling system for a specified level.
 * @param level  Level Id.
 * @return Returns a const reference to the tiling system for this level.
 */
const midgard::Tiles<midgard::PointLL>& TileHierarchy::get_tiling(const uint8_t level) {
  const auto& transit_level = GetTransitLevel();
  if (level < levels().size()) {
    return levels()[level].tiles;
  } else if (level == transit_level.level) {
    return transit_level.tiles;
  }
  throw std::runtime_error("Invalid level Id for TileHierarchy::get_tiling");
}

GraphId TileHierarchy::parent(const GraphId& child_tile_id) {
  // bail if there is no parent
  if (child_tile_id.level() == 0)
    return GraphId(kInvalidGraphId);
  // get the tilings so we can use coordinates to pick the parent for the child
  auto parent_level = child_tile_id.level() - 1;
  const auto& parent_tiling = get_tiling(parent_level);
  const auto& child_tiling = get_tiling(child_tile_id.level());
  // grab just off of the child's corner to avoid edge cases
  auto corner = child_tiling.Base(child_tile_id.tileid()) +
                midgard::VectorXY<double>{parent_tiling.TileSize() / 2, parent_tiling.TileSize() / 2};
  // pick the parent from the child's coordinate
  auto parent_tile_index = parent_tiling.TileId(corner);
  return GraphId(parent_tile_index, parent_level, 0);
}

} // namespace baldr
} // namespace valhalla
