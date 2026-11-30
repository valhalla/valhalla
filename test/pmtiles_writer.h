#pragma once

#include "baldr/tilegetter.h"
#include "src/skadi/pmtiles.h"

#include <webp/encode.h>
#include <zlib.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace test {

struct pmtiles_writer_options {
  valhalla::skadi::pmtiles_compression internal_compression =
      valhalla::skadi::pmtiles_compression::kNone;
  // 0 keeps every entry in the root, otherwise entries go into leaves of this many entries
  size_t leaf_entries = 0;
  // merge consecutive tile ids with identical bytes into one entry
  bool run_length = true;
  // share one data blob between identical tiles, which yields non-contiguous offsets
  bool dedupe = true;
  valhalla::skadi::pmtiles_tile_type tile_type = valhalla::skadi::pmtiles_tile_type::kWebp;
};

struct pmtiles_tile {
  valhalla::skadi::tile_key key;
  std::string data;
};

inline void pmtiles_put_le(std::string& out, uint64_t v, int n) {
  for (int i = 0; i < n; ++i) {
    out.push_back(static_cast<char>((v >> (8 * i)) & 0xff));
  }
}

inline void pmtiles_put_varint(std::string& out, uint64_t v) {
  while (v >= 0x80) {
    out.push_back(static_cast<char>((v & 0x7f) | 0x80));
    v >>= 7;
  }
  out.push_back(static_cast<char>(v));
}

inline std::string pmtiles_gzip(const std::string& in) {
  z_stream s{};
  if (deflateInit2(&s, Z_BEST_COMPRESSION, Z_DEFLATED, 15 + 16, 8, Z_DEFAULT_STRATEGY) != Z_OK) {
    throw std::runtime_error("deflateInit2 failed");
  }
  std::string out(deflateBound(&s, in.size()), '\0');
  s.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(in.data()));
  s.avail_in = static_cast<uInt>(in.size());
  s.next_out = reinterpret_cast<Bytef*>(out.data());
  s.avail_out = static_cast<uInt>(out.size());
  if (deflate(&s, Z_FINISH) != Z_STREAM_END) {
    deflateEnd(&s);
    throw std::runtime_error("deflate failed");
  }
  out.resize(s.total_out);
  deflateEnd(&s);
  return out;
}

// Inverse of valhalla::skadi::zxy_to_tileid
inline valhalla::skadi::tile_key tileid_to_zxy(uint64_t tile_id) {
  for (uint8_t z = 0; z <= valhalla::skadi::kPmtilesMaxZoom; ++z) {
    const uint64_t base = ((uint64_t(1) << (2 * z)) - 1) / 3;
    const uint64_t count = uint64_t(1) << (2 * z);
    if (tile_id - base >= count) {
      continue;
    }
    uint64_t t = tile_id - base, x = 0, y = 0;
    const uint64_t n = uint64_t(1) << z;
    for (uint64_t s = 1; s < n; s <<= 1) {
      const uint64_t rx = 1 & (t / 2);
      const uint64_t ry = 1 & (t ^ rx);
      if (ry == 0) {
        if (rx == 1) {
          x = s - 1 - x;
          y = s - 1 - y;
        }
        std::swap(x, y);
      }
      x += s * rx;
      y += s * ry;
      t /= 4;
    }
    return {z, static_cast<uint32_t>(x), static_cast<uint32_t>(y)};
  }
  throw std::invalid_argument("PMTiles tile id " + std::to_string(tile_id) + " exceeds zoom 31");
}

inline std::string
pmtiles_encode_directory(const std::vector<valhalla::skadi::pmtiles_entry>& entries,
                         valhalla::skadi::pmtiles_compression compression) {
  std::string out;
  pmtiles_put_varint(out, entries.size());
  uint64_t last_id = 0;
  for (const auto& e : entries) {
    pmtiles_put_varint(out, e.tile_id - last_id);
    last_id = e.tile_id;
  }
  for (const auto& e : entries) {
    pmtiles_put_varint(out, e.run_length);
  }
  for (const auto& e : entries) {
    pmtiles_put_varint(out, e.length);
  }
  uint64_t next_byte = 0;
  for (size_t i = 0; i < entries.size(); ++i) {
    const auto& e = entries[i];
    pmtiles_put_varint(out, i > 0 && e.offset == next_byte ? 0 : e.offset + 1);
    next_byte = e.offset + e.length;
  }
  return compression == valhalla::skadi::pmtiles_compression::kGzip ? pmtiles_gzip(out) : out;
}

// Serializes a PMTiles v3 archive: header, root, metadata, leaves, tile data.
inline std::string write_pmtiles(std::vector<pmtiles_tile> tiles,
                                 const pmtiles_writer_options& options = {}) {
  std::vector<std::pair<uint64_t, const std::string*>> by_id;
  uint8_t min_zoom = 255, max_zoom = 0;
  for (const auto& t : tiles) {
    by_id.emplace_back(valhalla::skadi::zxy_to_tileid(t.key), &t.data);
    min_zoom = std::min(min_zoom, t.key.z);
    max_zoom = std::max(max_zoom, t.key.z);
  }
  if (by_id.empty()) {
    min_zoom = 0;
  }
  std::sort(by_id.begin(), by_id.end());

  std::string data;
  std::map<std::string, uint64_t> blobs;
  std::vector<valhalla::skadi::pmtiles_entry> entries;
  uint64_t contents = 0;
  for (const auto& [id, bytes] : by_id) {
    if (bytes->empty()) {
      throw std::invalid_argument("PMTiles tiles must not be empty");
    }
    if (options.run_length && !entries.empty() &&
        entries.back().tile_id + entries.back().run_length == id &&
        data.compare(entries.back().offset, entries.back().length, *bytes) == 0) {
      ++entries.back().run_length;
      continue;
    }
    uint64_t offset = data.size();
    auto blob = options.dedupe ? blobs.find(*bytes) : blobs.end();
    if (blob != blobs.end()) {
      offset = blob->second;
    } else {
      data += *bytes;
      blobs.emplace(*bytes, offset);
      ++contents;
    }
    entries.push_back({id, offset, static_cast<uint32_t>(bytes->size()), 1});
  }

  std::vector<valhalla::skadi::pmtiles_entry> root;
  std::string leaves;
  if (options.leaf_entries == 0) {
    root = entries;
  } else {
    for (size_t i = 0; i < entries.size(); i += options.leaf_entries) {
      const std::vector<valhalla::skadi::pmtiles_entry> chunk(entries.begin() + i,
                                                              entries.begin() +
                                                                  std::min(entries.size(),
                                                                           i + options.leaf_entries));
      const std::string leaf = pmtiles_encode_directory(chunk, options.internal_compression);
      root.push_back({chunk.front().tile_id, leaves.size(), static_cast<uint32_t>(leaf.size()), 0});
      leaves += leaf;
    }
  }
  const std::string root_bytes = pmtiles_encode_directory(root, options.internal_compression);
  const std::string metadata =
      options.internal_compression == valhalla::skadi::pmtiles_compression::kGzip ? pmtiles_gzip("{}")
                                                                                  : std::string("{}");

  const uint64_t root_offset = valhalla::skadi::kPmtilesHeaderSize;
  const uint64_t metadata_offset = root_offset + root_bytes.size();
  const uint64_t leaves_offset = metadata_offset + metadata.size();
  const uint64_t data_offset = leaves_offset + leaves.size();

  std::string out = "PMTiles";
  out.push_back(3);
  pmtiles_put_le(out, root_offset, 8);
  pmtiles_put_le(out, root_bytes.size(), 8);
  pmtiles_put_le(out, metadata_offset, 8);
  pmtiles_put_le(out, metadata.size(), 8);
  pmtiles_put_le(out, leaves_offset, 8);
  pmtiles_put_le(out, leaves.size(), 8);
  pmtiles_put_le(out, data_offset, 8);
  pmtiles_put_le(out, data.size(), 8);
  pmtiles_put_le(out, by_id.size(), 8);
  pmtiles_put_le(out, entries.size(), 8);
  pmtiles_put_le(out, contents, 8);
  out.push_back(1);
  out.push_back(static_cast<char>(options.internal_compression));
  out.push_back(static_cast<char>(valhalla::skadi::pmtiles_compression::kNone));
  out.push_back(static_cast<char>(options.tile_type));
  out.push_back(static_cast<char>(min_zoom));
  out.push_back(static_cast<char>(max_zoom));
  const auto put_position = [&out](double lon, double lat) {
    pmtiles_put_le(out, static_cast<uint32_t>(static_cast<int32_t>(lon * 10000000)), 4);
    pmtiles_put_le(out, static_cast<uint32_t>(static_cast<int32_t>(lat * 10000000)), 4);
  };
  put_position(-180, -85.0511287);
  put_position(180, 85.0511287);
  out.push_back(static_cast<char>(min_zoom));
  put_position(0, 0);
  out += root_bytes;
  out += metadata;
  out += leaves;
  out += data;
  return out;
}

// In-memory byte source over one buffer that counts reads.
class memory_reader : public valhalla::skadi::byte_reader {
public:
  explicit memory_reader(std::string buffer) : buffer_(std::move(buffer)) {
  }

  std::vector<char> read(uint64_t offset, uint64_t length) override {
    reads_.fetch_add(1, std::memory_order_relaxed);
    if (offset > buffer_.size() || length > buffer_.size() - offset) {
      throw std::runtime_error("memory_reader: read past the end");
    }
    return {buffer_.begin() + offset, buffer_.begin() + offset + length};
  }

  uint64_t size() const override {
    return buffer_.size();
  }

  uint64_t reads() const {
    return reads_.load(std::memory_order_relaxed);
  }

  const std::string& buffer() const {
    return buffer_;
  }

private:
  std::string buffer_;
  std::atomic<uint64_t> reads_{0};
};

// 512x512 lossless Terrarium WebP of height(px, py); NaN heights are voids (RGB 0, 0, 0)
template <typename Height> std::string terrarium_webp(Height&& height) {
  std::vector<uint8_t> rgb(512 * 512 * 3, 0);
  for (uint32_t py = 0; py < 512; ++py) {
    for (uint32_t px = 0; px < 512; ++px) {
      const double h = height(px, py);
      if (std::isnan(h)) {
        continue;
      }
      const auto v = uint32_t(std::lround((h + 32768.0) * 256.0));
      uint8_t* p = &rgb[(size_t(py) * 512 + px) * 3];
      p[0] = uint8_t(v >> 16);
      p[1] = uint8_t(v >> 8);
      p[2] = uint8_t(v);
    }
  }
  uint8_t* out = nullptr;
  const size_t n = WebPEncodeLosslessRGB(rgb.data(), 512, 512, 512 * 3, &out);
  std::string webp(reinterpret_cast<const char*>(out), n);
  WebPFree(out);
  return webp;
}

// Range-capable getter over one buffer; modes simulate the server failures a range reader rejects.
class fake_range_getter : public valhalla::baldr::tile_getter_t {
public:
  enum class mode { kRange, kFull200, kShort, kNotFound, kUnavailable };

  explicit fake_range_getter(std::string buffer) : buffer_(std::move(buffer)) {
  }

  GET_response_t get(const std::string&, const uint64_t offset, const uint64_t size) override {
    ++requests;
    GET_response_t r;
    if (mode_ == mode::kNotFound || mode_ == mode::kUnavailable) {
      r.http_code_ = mode_ == mode::kNotFound ? 404 : 503;
      return r;
    }
    r.status_ = status_code_t::SUCCESS;
    if (mode_ == mode::kFull200 || size == 0) {
      r.http_code_ = 200;
      r.bytes_.assign(buffer_.begin(), buffer_.end());
      return r;
    }
    r.http_code_ = 206;
    const uint64_t begin = std::min<uint64_t>(offset, buffer_.size());
    uint64_t end = std::min<uint64_t>(offset + size, buffer_.size());
    if (mode_ == mode::kShort && end > begin) {
      --end;
    }
    r.bytes_.assign(buffer_.begin() + begin, buffer_.begin() + end);
    return r;
  }

  HEAD_response_t head(const std::string&, header_mask_t) override {
    return {};
  }

  bool gzipped() const override {
    return false;
  }

  void set_mode(mode m) {
    mode_ = m;
  }

  uint64_t requests = 0;

private:
  std::string buffer_;
  mode mode_ = mode::kRange;
};

} // namespace test
