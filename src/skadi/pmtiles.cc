#include "pmtiles.h"
#include "baldr/compression_utils.h"

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <utility>

namespace valhalla {
namespace skadi {

namespace {

constexpr int kMaxDirectoryDepth = 4;
constexpr size_t kMaxInflatedDirectory = 256 << 20;
// map and list nodes charged per cached leaf
constexpr size_t kLeafSlotOverhead = 128;

uint64_t read_le(const char* p, int n) {
  uint64_t v = 0;
  for (int i = n - 1; i >= 0; --i) {
    v = (v << 8) | static_cast<uint8_t>(p[i]);
  }
  return v;
}

uint64_t read_varint(const char*& p, const char* end) {
  uint64_t v = 0;
  for (int shift = 0; shift < 64; shift += 7) {
    if (p == end) {
      throw std::runtime_error("PMTiles directory is truncated");
    }
    const auto b = static_cast<uint8_t>(*p++);
    v |= uint64_t(b & 0x7f) << shift;
    if (!(b & 0x80)) {
      return v;
    }
  }
  throw std::runtime_error("PMTiles directory has an overlong varint");
}

std::vector<char> inflate_gzip(std::span<const char> data) {
  std::vector<char> out;
  size_t inflated = 0;
  bool fed = false;
  // input is handed over once, so a truncated stream fails when it asks for more
  const auto src = [&](z_stream& s) {
    if (!std::exchange(fed, true)) {
      s.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(data.data()));
      s.avail_in = static_cast<uInt>(data.size());
    }
  };
  const auto dst = [&](z_stream& s) {
    inflated = s.total_out;
    if (s.avail_out == 0) {
      if (out.size() >= kMaxInflatedDirectory) {
        throw std::length_error("PMTiles directory");
      }
      out.resize(std::max(out.size() * 2, std::max<size_t>(data.size() * 4, 1024)));
      s.next_out = reinterpret_cast<Bytef*>(out.data() + s.total_out);
      s.avail_out = static_cast<uInt>(out.size() - s.total_out);
    }
    return Z_NO_FLUSH;
  };
  if (!baldr::inflate(src, dst)) {
    throw std::runtime_error("PMTiles directory is not valid gzip, truncated or too big");
  }
  out.resize(inflated);
  return out;
}

uint64_t zoom_base(uint8_t z) {
  return ((uint64_t(1) << (2 * z)) - 1) / 3;
}

} // namespace

uint64_t pmtiles_header::archive_end() const {
  return std::max({uint64_t(kPmtilesHeaderSize), root_dir_offset + root_dir_length,
                   metadata_offset + metadata_length, leaf_dirs_offset + leaf_dirs_length,
                   tile_data_offset + tile_data_length});
}

pmtiles_header parse_pmtiles_header(std::span<const char> data) {
  if (data.size() < kPmtilesHeaderSize) {
    throw std::runtime_error("PMTiles header is truncated");
  }
  const char* p = data.data();
  if (std::memcmp(p, "PMTiles", 7) != 0) {
    throw std::runtime_error("Not a PMTiles archive (bad magic)");
  }
  if (static_cast<uint8_t>(p[7]) != 3) {
    throw std::runtime_error("Unsupported PMTiles version " +
                             std::to_string(static_cast<uint8_t>(p[7])));
  }
  pmtiles_header h;
  h.root_dir_offset = read_le(p + 8, 8);
  h.root_dir_length = read_le(p + 16, 8);
  h.metadata_offset = read_le(p + 24, 8);
  h.metadata_length = read_le(p + 32, 8);
  h.leaf_dirs_offset = read_le(p + 40, 8);
  h.leaf_dirs_length = read_le(p + 48, 8);
  h.tile_data_offset = read_le(p + 56, 8);
  h.tile_data_length = read_le(p + 64, 8);
  h.internal_compression = static_cast<pmtiles_compression>(p[97]);
  h.tile_compression = static_cast<pmtiles_compression>(p[98]);
  h.tile_type = static_cast<pmtiles_tile_type>(p[99]);
  h.min_zoom = static_cast<uint8_t>(p[100]);
  h.max_zoom = static_cast<uint8_t>(p[101]);

  if (h.min_zoom > h.max_zoom || h.max_zoom > kPmtilesMaxZoom) {
    throw std::runtime_error("PMTiles header has invalid zoom range " + std::to_string(h.min_zoom) +
                             "-" + std::to_string(h.max_zoom));
  }
  const uint64_t limit = std::numeric_limits<uint64_t>::max() / 2;
  for (uint64_t v :
       {h.root_dir_offset, h.root_dir_length, h.metadata_offset, h.metadata_length,
        h.leaf_dirs_offset, h.leaf_dirs_length, h.tile_data_offset, h.tile_data_length}) {
    if (v > limit) {
      throw std::runtime_error("PMTiles header has an out of range section");
    }
  }
  return h;
}

pmtiles_directory parse_pmtiles_directory(std::span<const char> data,
                                          pmtiles_compression compression) {
  std::vector<char> inflated;
  if (compression == pmtiles_compression::kGzip) {
    inflated = inflate_gzip(data);
    data = inflated;
  } else if (compression != pmtiles_compression::kNone) {
    throw std::runtime_error("Unsupported PMTiles internal compression " +
                             std::to_string(static_cast<int>(compression)));
  }

  const char* p = data.data();
  const char* end = p + data.size();
  const uint64_t n = read_varint(p, end);
  // every entry takes at least 4 one-byte varints
  if (n > uint64_t(end - p) / 4) {
    throw std::runtime_error("PMTiles directory entry count exceeds its size");
  }
  pmtiles_directory entries(n);
  uint64_t last_id = 0;
  for (auto& e : entries) {
    last_id += read_varint(p, end);
    e.tile_id = last_id;
  }
  for (auto& e : entries) {
    const uint64_t v = read_varint(p, end);
    if (v > std::numeric_limits<uint32_t>::max()) {
      throw std::runtime_error("PMTiles directory run_length out of range");
    }
    e.run_length = static_cast<uint32_t>(v);
  }
  for (auto& e : entries) {
    const uint64_t v = read_varint(p, end);
    if (v == 0 || v > std::numeric_limits<uint32_t>::max()) {
      throw std::runtime_error("PMTiles directory entry length out of range");
    }
    e.length = static_cast<uint32_t>(v);
  }
  for (size_t i = 0; i < entries.size(); ++i) {
    const uint64_t v = read_varint(p, end);
    if (v == 0 && i > 0) {
      entries[i].offset = entries[i - 1].offset + entries[i - 1].length;
    } else if (v == 0) {
      throw std::runtime_error("PMTiles directory first offset is 0");
    } else {
      entries[i].offset = v - 1;
    }
  }
  return entries;
}

uint64_t zxy_to_tileid(const tile_key& key) {
  if (key.z > kPmtilesMaxZoom) {
    throw std::invalid_argument("PMTiles zoom " + std::to_string(key.z) + " exceeds 31");
  }
  const uint64_t n = uint64_t(1) << key.z;
  if (key.x >= n || key.y >= n) {
    throw std::invalid_argument("PMTiles tile x/y out of range for zoom " + std::to_string(key.z));
  }
  uint64_t x = key.x, y = key.y, d = 0;
  for (uint64_t s = n >> 1; s > 0; s >>= 1) {
    const uint64_t rx = (x & s) ? 1 : 0;
    const uint64_t ry = (y & s) ? 1 : 0;
    d += s * s * ((3 * rx) ^ ry);
    if (ry == 0) {
      if (rx == 1) {
        x = n - 1 - x;
        y = n - 1 - y;
      }
      std::swap(x, y);
    }
  }
  return zoom_base(key.z) + d;
}

pmtiles_archive::pmtiles_archive(std::unique_ptr<byte_reader> reader, size_t leaf_cache_bytes)
    : reader_(std::move(reader)), leaves_(leaf_cache_bytes) {
  const std::vector<char> head = reader_->read(0, kPmtilesHeaderAndRootSize);
  header_ = parse_pmtiles_header(head);
  // a local archive is checked for truncation up front, a remote one (size unknown) on each read
  const uint64_t size = reader_->size();
  if (size != 0 && header_.archive_end() > size) {
    throw std::runtime_error("PMTiles archive is truncated: sections end at " +
                             std::to_string(header_.archive_end()) + ", size is " +
                             std::to_string(size));
  }
  if (header_.root_dir_length == 0) {
    throw std::runtime_error("PMTiles archive has an empty root directory");
  }
  if (header_.root_dir_offset > head.size() ||
      header_.root_dir_length > head.size() - header_.root_dir_offset) {
    throw std::runtime_error("PMTiles root directory is not within the first " +
                             std::to_string(kPmtilesHeaderAndRootSize) + " bytes");
  }
  root_ = parse_pmtiles_directory(std::span(head).subspan(header_.root_dir_offset,
                                                          header_.root_dir_length),
                                  header_.internal_compression);
}

std::vector<char> pmtiles_archive::read_exact(uint64_t offset, uint64_t length) const {
  auto bytes = reader_->read(offset, length);
  if (bytes.size() != length) {
    throw std::runtime_error("PMTiles archive is truncated: got " + std::to_string(bytes.size()) +
                             " of " + std::to_string(length) + " bytes at " + std::to_string(offset));
  }
  return bytes;
}

pmtiles_archive::directory_ptr pmtiles_archive::leaf(uint64_t offset, uint32_t length) const {
  if (auto dir = leaves_.find(offset)) {
    return dir;
  }
  if (offset > header_.leaf_dirs_length || length > header_.leaf_dirs_length - offset) {
    throw std::runtime_error("PMTiles leaf directory lies outside the leaf section");
  }
  auto parsed = std::make_shared<const pmtiles_directory>(
      parse_pmtiles_directory(read_exact(header_.leaf_dirs_offset + offset, length),
                              header_.internal_compression));
  return leaves_.insert(offset, parsed, parsed->size() * sizeof(pmtiles_entry) + kLeafSlotOverhead);
}

std::optional<pmtiles_entry> pmtiles_archive::find(uint64_t tile_id) const {
  const pmtiles_directory* dir = &root_;
  directory_ptr holder;
  for (int depth = 0; depth < kMaxDirectoryDepth; ++depth) {
    auto it = std::upper_bound(dir->begin(), dir->end(), tile_id,
                               [](uint64_t id, const pmtiles_entry& e) { return id < e.tile_id; });
    if (it == dir->begin()) {
      return std::nullopt;
    }
    const pmtiles_entry& e = *std::prev(it);
    if (e.run_length == 0) {
      holder = leaf(e.offset, e.length);
      dir = holder.get();
      continue;
    }
    if (tile_id - e.tile_id < e.run_length) {
      return e;
    }
    return std::nullopt;
  }
  throw std::runtime_error("PMTiles leaf directories are nested too deep");
}

std::optional<pmtiles_entry> pmtiles_archive::locate(const tile_key& key) const {
  if (key.z < header_.min_zoom || key.z > header_.max_zoom || key.x >= (uint64_t(1) << key.z) ||
      key.y >= (uint64_t(1) << key.z)) {
    return std::nullopt;
  }
  return find(zxy_to_tileid(key));
}

std::vector<char> pmtiles_archive::tile(const tile_key& key) const {
  const auto entry = locate(key);
  if (!entry) {
    return {};
  }
  if (entry->offset > header_.tile_data_length ||
      entry->length > header_.tile_data_length - entry->offset) {
    throw std::runtime_error("PMTiles tile lies outside the tile data section");
  }
  return read_exact(header_.tile_data_offset + entry->offset, entry->length);
}

mmap_reader::mmap_reader(const std::string& path) {
  size_ = std::filesystem::file_size(path);
  if (size_ == 0) {
    return;
  }
  map_.map_readonly(path, size_, POSIX_MADV_RANDOM);
}

std::vector<char> mmap_reader::read(uint64_t offset, uint64_t length) {
  if (offset >= size_) {
    return {};
  }
  const char* begin = map_.get() + offset;
  return {begin, begin + std::min(length, size_ - offset)};
}

range_reader::range_reader(std::shared_ptr<baldr::tile_getter_t> getter, std::string url)
    : getter_(std::move(getter)), url_(std::move(url)) {
}

std::vector<char> range_reader::read(uint64_t offset, uint64_t length) {
  if (length == 0) {
    return {};
  }
  auto response = getter_->get(url_, offset, length);
  const std::string where = url_ + " bytes " + std::to_string(offset) + "-" +
                            std::to_string(offset + length - 1) + " (HTTP " +
                            std::to_string(response.http_code_) + ")";
  if (response.status_ != baldr::tile_getter_t::status_code_t::SUCCESS) {
    throw std::runtime_error("Couldn't read " + where);
  }
  if (response.http_code_ != 206) {
    throw std::runtime_error("Range request was not honoured for " + where);
  }
  if (response.bytes_.size() > length) {
    throw std::runtime_error("Got " + std::to_string(response.bytes_.size()) +
                             " bytes, more than requested, for " + where);
  }
  return std::move(response.bytes_);
}

} // namespace skadi
} // namespace valhalla
