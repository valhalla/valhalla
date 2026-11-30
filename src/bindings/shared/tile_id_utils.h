#ifndef VALHALLA_BINDINGS_TILE_ID_UTILS_H
#define VALHALLA_BINDINGS_TILE_ID_UTILS_H

#include "baldr/graphid.h"
#include "baldr/tilehierarchy.h"
#include "midgard/pointll.h"

#include <stdexcept>
#include <string>
#include <vector>

namespace valhalla::bindings {

namespace vb = valhalla::baldr;
namespace vm = valhalla::midgard;

// road levels + transit
inline const uint32_t MAX_LEVEL = vb::TileHierarchy::levels().back().level + 1;

inline void check_level(const uint32_t level) {
  if (level >= MAX_LEVEL) {
    throw std::invalid_argument("We only support " + std::to_string(MAX_LEVEL) +
                                " hierarchy levels.");
  }
}

inline void check_coord(const double minx, const double miny, const double maxx, const double maxy) {
  if (minx < -180. || maxx > 180. || miny < -90. || maxy > 90.) {
    throw std::invalid_argument("Invalid coordinate, remember it's (lon, lat)");
  }
}

inline std::vector<uint32_t> default_levels() {
  return {0, 1, 2};
}

/**
 * Given a polygon ring (as PointLL coords) and hierarchy levels, return all tile GraphIds
 * whose tiles are inside or intersect the ring.
 *
 * @param ring  The polygon ring coordinates (lon, lat). Will be closed and oriented automatically.
 * @param levels  Tile hierarchy levels to query. Empty means all road levels (0, 1, 2).
 * @return  Vector of tile-base GraphIds.
 */
inline std::vector<vb::GraphId> get_tile_ids_from_ring(std::vector<vm::PointLL> ring,
                                                       std::vector<uint32_t> levels) {
  if (levels.empty()) {
    levels = default_levels();
  }

  std::vector<vb::GraphId> result;
  for (const auto level : levels) {
    check_level(level);
    auto level_ids = vb::TileHierarchy::GetGraphIds(ring, static_cast<uint8_t>(level));
    result.insert(result.end(), level_ids.begin(), level_ids.end());
  }
  return result;
}

} // namespace valhalla::bindings

#endif // VALHALLA_BINDINGS_TILE_ID_UTILS_H
