#include "pmtiles_source.h"

#include <webp/decode.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace valhalla {
namespace skadi {

namespace {

// Mercator and Terrarium tile size in pixels
constexpr uint32_t kTileSize = 512;
// atan(sinh(pi)) in degrees
constexpr double kMaxMercatorLat = 85.0511287798066;
constexpr uint8_t kMaxMercatorZoom = 24;
constexpr size_t kPixels = size_t(kTileSize) * kTileSize;
// Smaller batches skip grouping by tile: the deferred list costs more than the lookups it saves
constexpr size_t kMinTileGroupedBatch = 16;
// A deferred point packs its z12 tile x, y (12 bits each) above its index, so one uint64 sorts
constexpr uint8_t kGroupZoom = 12;
constexpr int kIndexBits = 40;
constexpr uint64_t kIndexMask = (uint64_t(1) << kIndexBits) - 1;
constexpr uint64_t kNoGroup = std::numeric_limits<uint64_t>::max();
constexpr uint64_t kNoTile = std::numeric_limits<uint64_t>::max();
constexpr size_t kCursorSlots = 8;

// Global Web Mercator pixel coordinates; pixel (i, j) covers [i, i + 1) x [j, j + 1).
struct global_pixel {
  double x = 0;
  double y = 0;
};

// nullopt beyond kMaxMercatorLat (no data there, not clamped) and for |lon| > 360 or NaN
std::optional<global_pixel> to_global_pixel(double lon, double lat, uint8_t z) {
  if (!(std::abs(lat) <= kMaxMercatorLat) || !(std::abs(lon) <= 360.0) || z > kMaxMercatorZoom) {
    return std::nullopt;
  }
  const double world = double(kTileSize) * double(uint64_t(1) << z);
  const double phi = lat * (std::numbers::pi / 180.0);
  return global_pixel{(lon + 180.0) / 360.0 * world,
                      (1.0 - std::asinh(std::tan(phi)) / std::numbers::pi) / 2.0 * world};
}

// Exact: zooms differ by a power of two.
global_pixel rescale(const global_pixel& p, uint8_t from_z, uint8_t to_z) {
  const int shift = int(to_z) - int(from_z);
  return {std::ldexp(p.x, shift), std::ldexp(p.y, shift)};
}

// The tile holding a global pixel coordinate; x wraps at the antimeridian, y is clamped.
tile_key tile_of(const global_pixel& p, uint8_t z) {
  const int64_t n = int64_t(1) << z;
  int64_t x = int64_t(std::floor(p.x / kTileSize)) % n;
  x = x < 0 ? x + n : x;
  const int64_t y = std::clamp<int64_t>(int64_t(std::floor(p.y / kTileSize)), 0, n - 1);
  return {z, uint32_t(x), uint32_t(y)};
}

// The 2x2 pixel centres a bilinear sample blends: posts a (x, y), b (x + 1, y), c, d one row down.
struct footprint {
  struct post {
    uint8_t tile = 0; // index into `tiles`
    uint16_t px = 0;
    uint16_t py = 0;
  };

  uint8_t tile_count = 0;
  std::array<tile_key, 4> tiles{};
  std::array<post, 4> posts{};
  double fu = 0;
  double fv = 0;
};

// Posts past the poles repeat the edge row; x wraps at the antimeridian.
footprint footprint_at(const global_pixel& p, uint8_t z) {
  const int64_t world = int64_t(kTileSize) << z;
  const double fx = p.x - 0.5;
  const double fy = p.y - 0.5;
  const double i = std::floor(fx);
  const double j = std::floor(fy);

  footprint f;
  f.fu = fx - i;
  f.fv = fy - j;
  for (uint8_t k = 0; k < 4; ++k) {
    int64_t gx = (int64_t(i) + (k & 1)) % world;
    gx = gx < 0 ? gx + world : gx;
    const int64_t gy = std::clamp<int64_t>(int64_t(j) + (k >> 1), 0, world - 1);
    const tile_key key{z, uint32_t(gx / kTileSize), uint32_t(gy / kTileSize)};

    uint8_t t = 0;
    while (t < f.tile_count && f.tiles[t] != key) {
      ++t;
    }
    if (t == f.tile_count) {
      f.tiles[f.tile_count++] = key;
    }
    f.posts[k] = {t, uint16_t(gx % kTileSize), uint16_t(gy % kTileSize)};
  }
  return f;
}

// R * 256 + G + B / 256 - 32768, exact in float32 (24 significant bits); RGB (0, 0, 0) is a void.
float terrarium_height(uint8_t r, uint8_t g, uint8_t b) {
  const int32_t scaled = (int32_t(r) << 16 | int32_t(g) << 8 | int32_t(b)) - (32768 << 8);
  return scaled == -(32768 << 8) ? std::numeric_limits<float>::quiet_NaN()
                                 : float(scaled) * (1.0f / 256.0f);
}

// 512x512 Terrarium WebP to float32; throws naming `key` on bad input
std::shared_ptr<const float[]> decode_terrarium(std::span<const char> webp, const tile_key& key) {
  const auto fail = [&key](const char* reason) {
    return std::runtime_error("PMTiles elevation tile " + std::to_string(key.z) + "/" +
                              std::to_string(key.x) + "/" + std::to_string(key.y) + ": " + reason);
  };
  int width = 0;
  int height = 0;
  const std::unique_ptr<uint8_t, decltype(&WebPFree)>
      rgb(WebPDecodeRGB(reinterpret_cast<const uint8_t*>(webp.data()), webp.size(), &width, &height),
          &WebPFree);
  if (!rgb) {
    throw fail("not a valid WebP image");
  }
  if (width != int(kTileSize) || height != int(kTileSize)) {
    throw fail("Terrarium tile is not 512x512");
  }

  auto pixels = std::make_shared_for_overwrite<float[]>(kPixels);
  const uint8_t* src = rgb.get();
  for (size_t i = 0; i < kPixels; ++i, src += 3) {
    pixels[i] = terrarium_height(src[0], src[1], src[2]);
  }
  return pixels;
}

// float32 posts with NaN voids, blended with the weights and operation order of the HGT kernel
double bilinear(const float v[4], double fu, double fv) {
  const double u_inv = 1 - fu;
  const double v_inv = 1 - fv;
  double w[4] = {u_inv * v_inv, fu * v_inv, u_inv * fv, fu * fv};
  double h[4];
  for (int i = 0; i < 4; ++i) {
    const bool valid = !std::isnan(v[i]);
    h[i] = valid ? double(v[i]) : 0.0;
    w[i] = valid ? w[i] : 0.0;
  }
  double value = h[0] * w[0] + h[1] * w[1];
  double adjust = w[0] + w[1];
  value += h[2] * w[2] + h[3] * w[3];
  adjust += w[2] + w[3];
  return adjust == 0 ? kNoDataValue : value / adjust;
}

uint64_t group_of(const midgard::PointLL& coord) {
  const auto p = to_global_pixel(coord.lng(), coord.lat(), kGroupZoom);
  if (!p) {
    return kNoGroup;
  }
  const tile_key k = tile_of(*p, kGroupZoom);
  return (uint64_t(k.x) << kGroupZoom | k.y) << kIndexBits;
}

} // namespace

// Per-batch state, never shared between threads: pinned decoded tiles and memoised availability
struct pmtiles_cursor {
  struct pin {
    uint64_t key = kNoTile;
    std::shared_ptr<const float[]> tile;
    // the last point that used it; the least recent pin is replaced
    uint64_t used = 0;
  };
  struct availability {
    uint64_t key = kNoTile;
    bool exists = false;
  };

  std::array<pin, kCursorSlots> pins;
  // replaced round robin
  std::array<availability, kCursorSlots> known;
  size_t next_known = 0;
  uint64_t point = 0;
};

pmtiles_source::pmtiles_source(std::unique_ptr<byte_reader> reader,
                               size_t cache_bytes,
                               uint8_t max_zoom)
    : reader_(std::move(reader)), archive_(*reader_), cache_(cache_bytes) {
  const pmtiles_header& h = archive_.header();
  if (h.tile_type != pmtiles_tile_type::kWebp) {
    throw std::runtime_error("PMTiles elevation needs WebP tiles, the archive has tile type " +
                             std::to_string(int(h.tile_type)));
  }
  if (h.tile_compression != pmtiles_compression::kNone &&
      h.tile_compression != pmtiles_compression::kUnknown) {
    throw std::runtime_error("PMTiles elevation needs uncompressed tiles, the archive has " +
                             std::to_string(int(h.tile_compression)));
  }
  max_zoom_ = std::min({max_zoom, h.max_zoom, kMaxMercatorZoom});
  min_zoom_ = h.min_zoom;
  if (max_zoom_ < min_zoom_) {
    throw std::runtime_error("PMTiles elevation archive has no zoom between " +
                             std::to_string(int(min_zoom_)) + " and " +
                             std::to_string(int(max_zoom_)));
  }
}

double pmtiles_source::get(const midgard::PointLL& coord) {
  pmtiles_cursor cursor;
  return get(coord, cursor);
}

std::vector<double> pmtiles_source::get_all(std::span<const midgard::PointLL> coords) {
  std::vector<double> out(coords.size());
  pmtiles_cursor cursor;
  if (coords.size() < kMinTileGroupedBatch || coords.size() > kIndexMask) {
    for (size_t i = 0; i < coords.size(); ++i) {
      out[i] = get(coords[i], cursor);
    }
    return out;
  }

  // points in other z12 tiles go after, sorted by tile, so the cursor pins one area at a time
  std::vector<uint64_t> deferred;
  const uint64_t first_group = group_of(coords[0]);
  for (size_t i = 0; i < coords.size(); ++i) {
    const uint64_t group = group_of(coords[i]);
    if (group == first_group || group == kNoGroup) {
      out[i] = get(coords[i], cursor);
    } else {
      deferred.push_back(group | i);
    }
  }
  std::sort(deferred.begin(), deferred.end());
  for (const uint64_t d : deferred) {
    const size_t i = d & kIndexMask;
    out[i] = get(coords[i], cursor);
  }
  return out;
}

double pmtiles_source::get(const midgard::PointLL& coord, pmtiles_cursor& cursor) {
  ++cursor.point;
  const auto p = to_global_pixel(coord.lng(), coord.lat(), max_zoom_);
  if (!p) {
    return kNoDataValue;
  }
  // the highest zoom whose footprint tiles all exist
  for (int z = max_zoom_; z >= int(min_zoom_); --z) {
    const footprint f = footprint_at(rescale(*p, max_zoom_, uint8_t(z)), uint8_t(z));
    bool all = true;
    for (uint8_t t = 0; t < f.tile_count && all; ++t) {
      all = has(f.tiles[t], cursor);
    }
    if (!all) {
      continue;
    }
    const float* tiles[4];
    for (uint8_t t = 0; t < f.tile_count; ++t) {
      tiles[t] = acquire(f.tiles[t], cursor);
    }
    float v[4];
    for (size_t k = 0; k < 4; ++k) {
      const auto& post = f.posts[k];
      v[k] = tiles[post.tile][size_t(post.py) * kTileSize + post.px];
    }
    return bilinear(v, f.fu, f.fv);
  }
  return kNoDataValue;
}

const float* pmtiles_source::acquire(const tile_key& key, pmtiles_cursor& cursor) {
  const uint64_t packed = key.pack();
  auto victim = cursor.pins.begin();
  for (auto it = cursor.pins.begin(); it != cursor.pins.end(); ++it) {
    if (it->key == packed) {
      it->used = cursor.point;
      return it->tile.get();
    }
    if (it->used < victim->used) {
      victim = it;
    }
  }

  // a footprint has at most 4 tiles, so the least recent of 8 pins is never one of this point's
  auto tile = cache_.find(packed);
  if (!tile) {
    tile = cache_.insert(packed, decode_terrarium(archive_.tile(key), key), kPixels * sizeof(float));
  }
  *victim = {packed, std::move(tile), cursor.point};
  return victim->tile.get();
}

bool pmtiles_source::has(const tile_key& key, pmtiles_cursor& cursor) const {
  const uint64_t packed = key.pack();
  for (const auto& known : cursor.known) {
    if (known.key == packed) {
      return known.exists;
    }
  }
  auto& known = cursor.known[cursor.next_known++ % kCursorSlots];
  known = {packed, archive_.locate(key).has_value()};
  return known.exists;
}

} // namespace skadi
} // namespace valhalla
