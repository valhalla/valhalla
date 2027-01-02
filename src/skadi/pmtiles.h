#pragma once

#include "lru_cache.h"

#include <valhalla/baldr/tilegetter.h>
#include <valhalla/midgard/sequence.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace valhalla {
namespace skadi {

constexpr size_t kPmtilesHeaderSize = 127;
// the spec keeps the header and the root directory within the first 16 KiB
constexpr size_t kPmtilesHeaderAndRootSize = 16384;
constexpr uint8_t kPmtilesMaxZoom = 31;
constexpr size_t kDefaultLeafCacheBytes = 64 << 20;

// z/x/y address of a PMTiles tile
struct tile_key {
  uint8_t z = 0;
  uint32_t x = 0;
  uint32_t y = 0;

  uint64_t pack() const {
    return (uint64_t(z) << 58) | (uint64_t(x) << 29) | uint64_t(y);
  }
  bool operator==(const tile_key&) const = default;
};

// Interface to abstract from reading via HTTP range requests or via mmap
class byte_reader {
public:
  virtual ~byte_reader() = default;
  // up to `length` bytes, fewer only where the source ends
  virtual std::vector<char> read(uint64_t offset, uint64_t length) = 0;
  // 0 when the size is unknown, as for a remote source
  virtual uint64_t size() const = 0;
};

enum class pmtiles_compression : uint8_t {
  kUnknown = 0,
  kNone = 1,
  kGzip = 2,
  kBrotli = 3,
  kZstd = 4
};

enum class pmtiles_tile_type : uint8_t {
  kUnknown = 0,
  kMvt = 1,
  kPng = 2,
  kJpeg = 3,
  kWebp = 4,
  kAvif = 5,
  kMlt = 6
};

// Fixed 127-byte header of a PMTiles v3 archive
struct pmtiles_header {
  uint64_t root_dir_offset = 0;
  uint64_t root_dir_length = 0;
  uint64_t metadata_offset = 0;
  uint64_t metadata_length = 0;
  uint64_t leaf_dirs_offset = 0;
  uint64_t leaf_dirs_length = 0;
  uint64_t tile_data_offset = 0;
  uint64_t tile_data_length = 0;
  pmtiles_compression internal_compression = pmtiles_compression::kUnknown;
  pmtiles_compression tile_compression = pmtiles_compression::kUnknown;
  pmtiles_tile_type tile_type = pmtiles_tile_type::kUnknown;
  uint8_t min_zoom = 0;
  uint8_t max_zoom = 0;

  // the smallest archive size that holds every section
  uint64_t archive_end() const;
};

// run_length == 0 marks a leaf directory pointer, whose offset is relative to the leaf section
struct pmtiles_entry {
  uint64_t tile_id = 0;
  uint64_t offset = 0;
  uint32_t length = 0;
  uint32_t run_length = 0;
  bool operator==(const pmtiles_entry&) const = default;
};

// Entries sorted by tile id: the root directory, or a leaf directory the root points to
using pmtiles_directory = std::vector<pmtiles_entry>;

// Throw std::runtime_error on bad magic, version, truncated input or unsupported compression.
pmtiles_header parse_pmtiles_header(std::span<const char> data);
pmtiles_directory parse_pmtiles_directory(std::span<const char> data,
                                          pmtiles_compression compression);

// Hilbert tile id; throws std::invalid_argument for z > 31 or x/y >= 2^z.
uint64_t zxy_to_tileid(const tile_key& key);

// PMTiles v3 archive; safe for concurrent use.
class pmtiles_archive {
public:
  explicit pmtiles_archive(std::unique_ptr<byte_reader> reader,
                           size_t leaf_cache_bytes = kDefaultLeafCacheBytes);

  const pmtiles_header& header() const {
    return header_;
  }

  // the directory entry of a tile, whose offset is relative to the tile data section
  std::optional<pmtiles_entry> locate(const tile_key& key) const;

  // empty when the tile is missing; stored bytes as-is (see header().tile_compression)
  std::vector<char> tile(const tile_key& key) const;

private:
  using directory_ptr = std::shared_ptr<const pmtiles_directory>;

  directory_ptr leaf(uint64_t offset, uint32_t length) const;
  std::optional<pmtiles_entry> find(uint64_t tile_id) const;
  // throws when the archive ends first
  std::vector<char> read_exact(uint64_t offset, uint64_t length) const;

  std::unique_ptr<byte_reader> reader_;
  pmtiles_header header_;
  pmtiles_directory root_;

  mutable lru_cache<pmtiles_directory> leaves_;
};

// Read-only mmap of a local file
class mmap_reader : public byte_reader {
public:
  explicit mmap_reader(const std::string& path);
  std::vector<char> read(uint64_t offset, uint64_t length) override;
  uint64_t size() const override {
    return size_;
  }

private:
  uint64_t size_ = 0;
  midgard::mem_map<char> map_;
};

// HTTP range reads; every response must be a 206 of at most the requested length.
class range_reader : public byte_reader {
public:
  range_reader(std::shared_ptr<baldr::tile_getter_t> getter, std::string url);

  std::vector<char> read(uint64_t offset, uint64_t length) override;
  uint64_t size() const override {
    return 0;
  }

private:
  std::shared_ptr<baldr::tile_getter_t> getter_;
  std::string url_;
};

} // namespace skadi
} // namespace valhalla
