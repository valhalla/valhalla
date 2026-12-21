#pragma once

#include "lru_cache.h"

#include <valhalla/baldr/tilegetter.h>
#include <valhalla/skadi/sample.h>

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

namespace valhalla {
namespace skadi {

enum class format_t : uint8_t { RAW, GZIP, LZ4 };

// the source file of one 1x1 degree cell
struct hgt_file {
  std::string path;
  format_t format;
};

struct hgt_cell;
class tile_data;

// 1x1 degree SRTM cells (.hgt, .hgt.gz, .hgt.lz4) found under a directory; a cell missing there
// is fetched from a `{tilePath}` URL into it
class hgt_source final : public sample {
public:
  explicit hgt_source(const std::string& data_source,
                      std::unique_ptr<baldr::tile_getter_t> remote_loader = nullptr,
                      std::string url = "",
                      size_t cache_bytes = kDefaultElevationCacheSize);
  ~hgt_source() override;

  double get(const midgard::PointLL& coord) override;
  std::vector<double> get_all(std::span<const midgard::PointLL> coords) override;

private:
  // `tile` holds the cell of the previous sample, so a run of samples in one cell looks it up once
  double get(const midgard::PointLL& coord, tile_data& tile);
  // null if the cell has no file
  std::shared_ptr<const hgt_cell> source(uint16_t index);
  bool fetch(uint16_t index);

  // files found under `data_source_`; any other cell is looked up at its default path
  std::unordered_map<uint16_t, hgt_file> files_;
  lru_cache<hgt_cell> cells_;
  std::string data_source_;
  std::string url_;
  std::unique_ptr<baldr::tile_getter_t> remote_loader_;
};

// The index of the HGT tile holding a coordinate
uint16_t get_tile_index(const midgard::PointLL& coord);

// The file name of the HGT tile with that index, e.g. "/N40/N40W074.hgt"
std::string get_hgt_file_name(uint16_t index);

} // namespace skadi
} // namespace valhalla
