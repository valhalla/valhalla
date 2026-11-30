#pragma once

#include <valhalla/baldr/graphid.h>

#include <cstddef>
#include <string>
#include <vector>

namespace valhalla {
namespace baldr {

/**
 * Lists the tiles of a tile set.
 *
 * @param tile_source  A tile directory or a tile tar extract.
 * @return The tile base GraphIds of all uncompressed (.gph) tiles, sorted by level and tile index.
 */
std::vector<baldr::GraphId> list_tiles(const std::string& tile_source);

/**
 * Writes a tile tar extract: index.bin as the first entry, followed by the tiles.
 *
 * @param tile_source  A tile directory or a tile tar extract.
 * @param tile_extract The tar to (over)write in place, must not be tile_source.
 * @param tile_ids     Tiles to include, all tiles if empty. Tiles which aren't in the source
 *                     are skipped, so tile ids of e.g. TileHierarchy::GetGraphIds() can be used.
 * @return The number of tiles written.
 * @throws std::runtime_error if no tile was selected or the source/target can't be accessed.
 */
size_t build_tile_extract(const std::string& tile_source,
                          const std::string& tile_extract,
                          const std::vector<baldr::GraphId>& tile_ids = {});

/**
 * Writes a live traffic tar extract: index.bin as the first entry, followed by one traffic tile
 * per graph tile, sized for its directed edges and with all speeds unset.
 *
 * @param tile_source     A tile directory or a tile tar extract.
 * @param traffic_extract The tar to (over)write in place, must not be tile_source.
 * @param tile_ids        Tiles to include, same semantics as for build_tile_extract().
 * @return The number of traffic tiles written.
 * @throws std::runtime_error if no tile was selected or the source/target can't be accessed.
 */
size_t build_traffic_extract(const std::string& tile_source,
                             const std::string& traffic_extract,
                             const std::vector<baldr::GraphId>& tile_ids = {});

} // namespace baldr
} // namespace valhalla
