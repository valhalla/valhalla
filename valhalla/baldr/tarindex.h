#pragma once

#include <cstdint>
#include <string_view>

namespace valhalla {
namespace baldr {

// Name of the first entry of a tile tar extract. Its data is a packed array of TarIndexEntry,
// one per tile, so readers can locate tiles without scanning the tar (e.g. via HTTP ranges).
constexpr std::string_view kTarIndexFile = "index.bin";

struct TarIndexEntry {
  uint64_t offset;  // byte offset of the tile's data from the beginning of the tar
  uint32_t tile_id; // just level and tileindex hence fitting in 32bits
  uint32_t size;    // size of the tile in bytes
};

// on-disk format, read by GraphReader and every tool/binding that writes or parses index.bin
static_assert(sizeof(TarIndexEntry) == 16, "TarIndexEntry is a frozen on-disk format");

} // namespace baldr
} // namespace valhalla
