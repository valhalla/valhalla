#include "baldr/tile_extract.h"
#include "baldr/graphconstants.h"
#include "baldr/graphtile.h"
#include "baldr/graphtileheader.h"
#include "baldr/tarindex.h"
#include "baldr/tilehierarchy.h"
#include "baldr/traffictile.h"
#include "midgard/logging.h"
#include "midgard/sequence.h"

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace valhalla::baldr;

namespace {

// by level first, so the tar mirrors the tile directory layout
struct tile_order_t {
  bool operator()(const GraphId& a, const GraphId& b) const {
    return std::make_pair(a.level(), a.tileid()) < std::make_pair(b.level(), b.tileid());
  }
};

bool is_tile_path(const std::filesystem::path& path) {
  return path.extension() == valhalla::baldr::SUFFIX_NON_COMPRESSED;
}

// Uncompressed tiles of a tile directory or a (memory mapped) tile tar extract.
class tile_source_t {
public:
  explicit tile_source_t(const std::string& path) : path_(path) {
    if (std::filesystem::is_directory(path)) {
      for (uint8_t level = 0; level <= TileHierarchy::GetTransitLevel().level; ++level) {
        const auto level_dir = std::filesystem::path(path) / std::to_string(level);
        if (!std::filesystem::is_directory(level_dir)) {
          continue;
        }
        for (const auto& entry : std::filesystem::recursive_directory_iterator(level_dir)) {
          if (!entry.is_regular_file() || !is_tile_path(entry.path())) {
            continue;
          }
          try {
            tiles_.emplace(GraphId::FromTilePath(entry.path()), std::span<const char>{});
          } catch (...) {}
        }
      }
    } else if (std::filesystem::is_regular_file(path)) {
      tar_ = std::make_unique<valhalla::midgard::tar>(path);
      tar_->for_each([this](const std::string& name, const char* data, size_t size) {
        if (is_tile_path(name)) {
          try {
            // last one wins, like GraphReader when scanning a tar without index
            tiles_.insert_or_assign(GraphId::FromTilePath(name), std::span<const char>{data, size});
          } catch (...) {}
        }
        return true;
      });
    } else {
      throw std::runtime_error("Tile source is neither a directory nor a tar file: " + path);
    }
  }

  const std::string& path() const {
    return path_;
  }

  std::vector<GraphId> ids() const {
    std::vector<GraphId> ids;
    ids.reserve(tiles_.size());
    for (const auto& kv : tiles_) {
      ids.push_back(kv.first);
    }
    return ids;
  }

  // the requested tiles which exist in the source, sorted and deduplicated
  std::vector<GraphId> select(const std::vector<GraphId>& tile_ids) const {
    if (tile_ids.empty()) {
      return ids();
    }
    std::vector<GraphId> selected;
    selected.reserve(tile_ids.size());
    for (const auto& id : tile_ids) {
      if (tiles_.count(id.tile_base())) {
        selected.push_back(id.tile_base());
      }
    }
    std::sort(selected.begin(), selected.end(), tile_order_t{});
    selected.erase(std::unique(selected.begin(), selected.end()), selected.end());
    return selected;
  }

  // the tile's bytes, at most max_size of them; valid until the next call
  std::span<const char> read(const GraphId& id,
                             size_t max_size = std::numeric_limits<size_t>::max()) {
    const auto& data = tiles_.at(id);
    if (tar_) {
      return data.first(std::min(data.size(), max_size));
    }

    const auto file = std::filesystem::path(path_) / GraphTile::FileSuffix(id);
    std::ifstream in(file, std::ios::binary | std::ios::ate);
    if (!in) {
      throw std::runtime_error("Could not open tile " + file.string());
    }
    buffer_.resize(std::min(static_cast<size_t>(in.tellg()), max_size));
    in.seekg(0);
    in.read(buffer_.data(), static_cast<std::streamsize>(buffer_.size()));
    if (!in) {
      throw std::runtime_error("Could not read tile " + file.string());
    }
    return buffer_;
  }

private:
  std::string path_;
  std::unique_ptr<valhalla::midgard::tar> tar_;
  // for tile dirs the spans are empty, the tiles are read on demand
  std::map<GraphId, std::span<const char>, tile_order_t> tiles_;
  std::vector<char> buffer_;
};

// tar entries always use forward slashes
std::string tar_name(const GraphId& id) {
  return std::filesystem::path(GraphTile::FileSuffix(id)).generic_string();
}

// Writes index.bin + one entry per tile, data_cb(id) provides each entry's bytes.
template <typename data_cb_t>
size_t write_extract(tile_source_t& source,
                     const std::vector<GraphId>& tile_ids,
                     const std::string& extract,
                     data_cb_t&& data_cb) {
  const auto selected = source.select(tile_ids);
  if (selected.empty()) {
    throw std::runtime_error("No tiles to write to " + extract);
  }

  // the source tar is memory mapped, truncating it would pull the data from under us
  std::error_code ec;
  if (std::filesystem::equivalent(source.path(), extract, ec)) {
    throw std::runtime_error("Can't write " + extract + " onto its own tile source");
  }

  const auto parent = std::filesystem::path(extract).parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent);
  }

  // reserve the index up front so readers find it first, then fill it in once all offsets are known
  valhalla::midgard::tar_writer writer(extract);
  std::vector<TarIndexEntry> index(selected.size());
  const auto index_offset = writer.reserve(kTarIndexFile, index.size() * sizeof(TarIndexEntry));

  for (size_t i = 0; i < selected.size(); ++i) {
    const auto& id = selected[i];
    const std::span<const char> data = data_cb(id);
    if (data.size() > std::numeric_limits<uint32_t>::max()) {
      throw std::runtime_error("Tile " + tar_name(id) + " is too large for " +
                               std::string(kTarIndexFile));
    }
    index[i] = {writer.add(tar_name(id), data.data(), data.size()), static_cast<uint32_t>(id.value),
                static_cast<uint32_t>(data.size())};
    LOG_DEBUG("Added {} at offset {} with size {}", tar_name(id), index[i].offset, index[i].size);
  }

  writer.write_at(index_offset, reinterpret_cast<const char*>(index.data()),
                  index.size() * sizeof(TarIndexEntry));
  writer.finalize();
  return selected.size();
}

} // namespace

namespace valhalla {
namespace baldr {

std::vector<GraphId> list_tiles(const std::string& tile_source) {
  return tile_source_t(tile_source).ids();
}

size_t build_tile_extract(const std::string& tile_source,
                          const std::string& tile_extract,
                          const std::vector<GraphId>& tile_ids) {
  tile_source_t source(tile_source);
  auto count = write_extract(source, tile_ids, tile_extract,
                             [&source](const GraphId& id) { return source.read(id); });
  LOG_INFO("Finished tarring {} tiles to {}", count, tile_extract);
  return count;
}

size_t build_traffic_extract(const std::string& tile_source,
                             const std::string& traffic_extract,
                             const std::vector<GraphId>& tile_ids) {
  tile_source_t source(tile_source);
  std::vector<char> traffic_tile;
  auto count = write_extract(source, tile_ids, traffic_extract, [&](const GraphId& id) {
    const auto tile = source.read(id, sizeof(GraphTileHeader));
    if (tile.size() < sizeof(GraphTileHeader)) {
      throw std::runtime_error("Tile " + tar_name(id) + " is smaller than its header");
    }
    GraphTileHeader tile_header;
    std::memcpy(static_cast<void*>(&tile_header), tile.data(), sizeof(GraphTileHeader));

    TrafficTileHeader header{};
    header.tile_id = id.value;
    header.directed_edge_count = tile_header.directededgecount();
    header.traffic_tile_version = TRAFFIC_TILE_VERSION;

    // all speeds unset
    traffic_tile.assign(sizeof(TrafficTileHeader) +
                            sizeof(TrafficSpeed) * static_cast<size_t>(header.directed_edge_count),
                        0);
    std::memcpy(traffic_tile.data(), &header, sizeof(header));
    return std::span<const char>(traffic_tile);
  });
  LOG_INFO("Finished creating {} traffic tiles in {}", count, traffic_extract);
  return count;
}

} // namespace baldr
} // namespace valhalla
