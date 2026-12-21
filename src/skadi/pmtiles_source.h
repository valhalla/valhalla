#pragma once

#include "lru_cache.h"
#include "pmtiles.h"

#include <valhalla/skadi/sample.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <vector>

namespace valhalla {
namespace skadi {

// 1024 decoded tiles of 1 MiB each
constexpr size_t kDefaultCacheBytes = size_t(1) << 30;

struct pmtiles_cursor;

// Terrarium WebP tiles of a PMTiles archive (Mapterhorn): each sample takes the highest zoom up to
// max_zoom() whose 4 bilinear posts all exist, decoded tiles are shared in one cache
class pmtiles_source final : public sample {
public:
  // throws on a bad, non-WebP or compressed archive, and when max_zoom is below the archive's zooms
  pmtiles_source(std::unique_ptr<byte_reader> reader,
                 size_t cache_bytes = kDefaultCacheBytes,
                 uint8_t max_zoom = kPmtilesMaxZoom);

  // reader errors (remote fetches) and corrupt tiles throw
  double get(const midgard::PointLL& coord) override;
  std::vector<double> get_all(std::span<const midgard::PointLL> coords) override;

  const pmtiles_header& header() const {
    return archive_.header();
  }
  // the highest zoom sampled: the archive's, capped by the constructor's max_zoom
  uint8_t max_zoom() const {
    return max_zoom_;
  }

private:
  double get(const midgard::PointLL& coord, pmtiles_cursor& cursor);
  const float* acquire(const tile_key& key, pmtiles_cursor& cursor);
  bool has(const tile_key& key, pmtiles_cursor& cursor) const;

  pmtiles_archive archive_;
  uint8_t max_zoom_ = 0;
  lru_cache<float[]> cache_;
};

} // namespace skadi
} // namespace valhalla
