#include "skadi/sample.h"
#include "baldr/compression_utils.h"
#include "filesystem_utils.h"
#include "lru_cache.h"
#include "midgard/logging.h"
#include "midgard/pointll.h"
#include "midgard/sequence.h"
#include "midgard/util.h"
#include "valhalla/baldr/curl_tilegetter.h"

#include <boost/property_tree/ptree.hpp>
#ifdef ENABLE_LZ4
#include <lz4frame.h>
#endif
#include <sys/stat.h>

#include <cmath>
#include <cstddef>
#include <filesystem>
#include <optional>
#include <regex>
#include <unordered_map>

namespace {
// srtmgl1 holds 1x1 degree tiles but oversamples the edge of the tile
// by .5 seconds on all sides. that means that the center of pixel 0 is
// located at the tiles lat,lon (which is important for bilinear filtering)
// it also means that there are 3601 pixels per row and per column
constexpr size_t HGT_DIM = 3601;
constexpr size_t HGT_PIXELS = HGT_DIM * HGT_DIM;
constexpr size_t HGT_BYTES = sizeof(int16_t) * HGT_PIXELS;
constexpr int16_t NO_DATA_VALUE = -32768;
constexpr int16_t NO_DATA_HIGH = 16384;
constexpr int16_t NO_DATA_LOW = -16384;
constexpr size_t TILE_COUNT = 180 * 360;
constexpr size_t CACHED_CELLS = 50;

// macro is faster than inline function for this...
#define out_of_range(v) v > NO_DATA_HIGH || v < NO_DATA_LOW

int16_t flip(int16_t value) {
  return ((value & 0xFF) << 8) | ((value >> 8) & 0xFF);
}

uint64_t file_size(const std::string& file_name) {
  // TODO: detect gzip and actually validate the uncompressed size?
  struct stat s {};
  int rc = stat(file_name.c_str(), &s);
  return rc == 0 ? s.st_size : -1;
}

} // namespace

namespace valhalla {
namespace skadi {

enum class format_t { UNKNOWN = 0, RAW = 1, GZIP = 2, LZ4 = 3 };

namespace {

// the source file of one 1x1 degree cell
struct hgt_file {
  std::string path;
  format_t format;
};

// Pixels of one cell: its raw file mapped, or its gz/lz4 file inflated. None for a corrupt file,
// which is cached too so it isn't inflated again.
struct hgt_cell {
  midgard::mem_map<char> raw;
  std::unique_ptr<char[]> unpacked;

  const int16_t* pixels() const {
    return reinterpret_cast<const int16_t*>(unpacked ? unpacked.get() : raw.get());
  }
};

bool unpack(const midgard::mem_map<char>& data, format_t format, char* unpacked) {
  if (format == format_t::GZIP) {
    // for setting where to read compressed data from
    auto src_func = [&data](z_stream& s) -> void {
      s.next_in = static_cast<Byte*>(static_cast<void*>(data.get()));
      s.avail_in = static_cast<unsigned int>(data.size());
    };

    // for setting where to write the uncompressed data to
    auto dst_func = [unpacked](z_stream& s) -> int {
      s.next_out = (Byte*)(unpacked);
      s.avail_out = HGT_BYTES;
      return Z_FINISH; // we know the output will hold all the input
    };

    // we have to unzip it
    if (!baldr::inflate(src_func, dst_func)) {
      LOG_WARN("Corrupt gzip elevation data");
      return false;
    }
  } else if (format == format_t::LZ4) {
#ifdef ENABLE_LZ4
    LZ4F_decompressionContext_t decode;
    LZ4F_decompressOptions_t options;
    LZ4F_createDecompressionContext(&decode, LZ4F_VERSION);

    // Take these two values locally, since LZ4F_decompress expects pointers...
    size_t src_size = data.size();
    size_t dest_size = HGT_BYTES;
    size_t result;

    do {
      result = LZ4F_decompress(decode, unpacked, &dest_size, data.get(), &src_size, &options);
      if (LZ4F_isError(result)) {
        LZ4F_freeDecompressionContext(decode);
        LOG_WARN("Corrupt lz4 elevation data");
        return false;
      }
    } while (result != 0);

    LZ4F_freeDecompressionContext(decode);
#else
    LOG_WARN("LZ4 elevation data found but LZ4 support is not compiled in");
    return false;
#endif
  } else {
    LOG_WARN("Corrupt elevation data of unknown type");
    return false;
  }

  return true;
}

std::optional<std::pair<uint16_t, format_t>> parse_hgt_name(const std::string& name) {
  std::smatch m;
  std::regex e(".*[/\\\\]([NS])([0-9]{2})([WE])([0-9]{3})\\.hgt(\\.(gz|lz4))?$");
  if (std::regex_search(name, m, e)) {
    // enum class format_t{ UNKNOWN = 0, GZIP = 1, RAW = 3, LZ4 = 4 };
    format_t fmt;
    if (m[5].matched) {
      if (m[5] == ".gz") {
        fmt = format_t::GZIP;
      } else if (m[5] == ".lz4") {
        fmt = format_t::LZ4;
      } else {
        fmt = format_t::UNKNOWN;
      }
    } else {
      fmt = format_t::RAW;
    }

    auto lon = valhalla::midgard::to_int(m[4].str()) * (m[3] == "E" ? 1 : -1) + 180;
    auto lat = valhalla::midgard::to_int(m[2].str()) * (m[1] == "N" ? 1 : -1) + 90;
    if (lon >= 0 && lon < 360 && lat >= 0 && lat < 180) {
      return std::make_pair(uint16_t(lat * 360 + lon), fmt);
    }
  }
  return std::nullopt;
}

// null if the file is missing or a raw one has the wrong size
std::shared_ptr<const hgt_cell> load(const hgt_file& file) {
  const auto size = file_size(file.path);
  if (size == uint64_t(-1) || (file.format == format_t::RAW && size != HGT_BYTES)) {
    return nullptr;
  }
  auto cell = std::make_shared<hgt_cell>();
  if (file.format == format_t::RAW) {
    cell->raw.map(file.path, size, POSIX_MADV_SEQUENTIAL, true);
    return cell;
  }
  midgard::mem_map<char> data(file.path, size, POSIX_MADV_SEQUENTIAL, true);
  cell->unpacked.reset(new char[HGT_BYTES]);
  if (!unpack(data, file.format, cell->unpacked.get())) {
    cell->unpacked.reset();
  }
  return cell;
}

} // namespace

// tile_data object holds unpacked elevation tile data
class tile_data {
private:
  // keeps the cell's pixels alive
  std::shared_ptr<const hgt_cell> owner;
  const int16_t* data;
  uint16_t index;

public:
  tile_data() : data(nullptr), index(TILE_COUNT) {
  }

  tile_data(uint16_t index, const int16_t* data, std::shared_ptr<const hgt_cell> owner)
      : owner(std::move(owner)), data(data), index(index) {
  }

  inline explicit operator bool() const {
    return data != nullptr;
  }

  uint16_t get_index() const {
    return index;
  }

  double get(double u, double v) const {
    // integer pixel
    size_t x = std::floor(u);
    size_t y = std::floor(v);

    // coefficients
    double u_ratio = u - x;
    double v_ratio = v - y;
    double u_inv = 1 - u_ratio;
    double v_inv = 1 - v_ratio;
    double a_coef = u_inv * v_inv;
    double b_coef = u_ratio * v_inv;
    double c_coef = u_inv * v_ratio;
    double d_coef = u_ratio * v_ratio;

    // values
    double adjust = 0;
    auto a = flip(data[y * HGT_DIM + x]);
    auto b = flip(data[y * HGT_DIM + x + 1]);
    if (out_of_range(a)) {
      a_coef = 0;
    }
    if (out_of_range(b)) {
      b_coef = 0;
    }

    // first part of the bilinear interpolation
    auto value = a * a_coef + b * b_coef;
    adjust += a_coef + b_coef;
    // LOG_INFO('{' + std::to_string(y * HGT_DIM + x) + ',' + std::to_string(a) + '}');
    // LOG_INFO('{' + std::to_string(y * HGT_DIM + x + 1) + ',' + std::to_string(b) + '}');
    // only need the second part if you aren't right on the row
    // this also protects from a corner case where you sample past the end of the image
    if (y < HGT_DIM - 1) {
      auto c = flip(data[(y + 1) * HGT_DIM + x]);
      auto d = flip(data[(y + 1) * HGT_DIM + x + 1]);
      if (out_of_range(c)) {
        c_coef = 0;
      }
      if (out_of_range(d)) {
        d_coef = 0;
      }
      // LOG_INFO('{' + std::to_string((y + 1) * HGT_DIM + x) + ',' + std::to_string(c) + '}');
      // LOG_INFO('{' + std::to_string((y + 1) * HGT_DIM + x + 1) + ',' + std::to_string(d) + '}');
      value += c * c_coef + d * d_coef;
      adjust += c_coef + d_coef;
    }
    // if we are missing everything then give up
    if (adjust == 0) {
      return get_no_data_value();
    }
    // if we were missing some we need to adjust by that
    return value / adjust;
  }
};

struct cache_t {
  // Files found under `data_source`; any other cell is looked up at its default path
  std::unordered_map<uint16_t, hgt_file> files;
  lru_cache<hgt_cell> cells{CACHED_CELLS * HGT_BYTES};
  // Elevation tile path
  std::string data_source;

  tile_data source(uint16_t index);
};

tile_data cache_t::source(uint16_t index) {
  // bail if it's out of bounds
  if (index >= TILE_COUNT) {
    return {};
  }

  auto cell = cells.find(index);
  if (!cell) {
    auto it = files.find(index);
    cell = load(it != files.end() ? it->second
                                  : hgt_file{data_source + get_hgt_file_name(index), format_t::RAW});
    if (!cell) {
      return {};
    }
    cell = cells.insert(index, std::move(cell), HGT_BYTES);
  }
  const int16_t* data = cell->pixels();
  return {index, data, std::move(cell)};
}

sample::sample(const boost::property_tree::ptree& pt)
    : sample(pt.get<std::string>("additional_data.elevation", "")) {
  url_ = pt.get<std::string>("additional_data.elevation_url", "");
  if (!url_.empty()) {
    auto max_concurrent_users = pt.get<size_t>("mjolnir.max_concurrent_reader_users", 1);
    remote_loader_ = std::make_unique<
        baldr::curl_tile_getter_t>(max_concurrent_users,
                                   pt.get<std::string>("mjolnir.user_agent", ""), false,
                                   pt.get<std::string>("additional_data.elevation_url_user_pw", ""));
  }

  // this line used only for testing, for more details check elevation_builder.cc
  remote_path_ = pt.get<std::string>("additional_data.elevation_dir", "");
}

sample::sample(const std::string& data_source) {
  // cache initialization logic moved to different a method
  // to make future constructor merging easier, see sample.h
  cache_initialisation(data_source);
}

sample::~sample() {
}

double sample::get(const midgard::PointLL& coord, tile_data& tile) {
  // check the cache and load
  auto lon = std::floor(coord.lng());
  auto lat = std::floor(coord.lat());
  auto index = static_cast<uint16_t>(lat + 90) * 360 + static_cast<uint16_t>(lon + 180);

  // the caller can pass a cached tile, so we only fetch one if its not the one they already have
  if (index != tile.get_index()) {
    tile = cache_->source(index);
    if (!tile && fetch(index)) {
      tile = cache_->source(index);
    }
    // a tile without data stays cached too: the rest of this call skips it, the next one retries
    if (!tile) {
      tile = tile_data(index, nullptr, nullptr);
    }
  }
  // also covers lat 90 at lon -180, whose index equals an empty tile's
  if (!tile) {
    return get_no_data_value();
  }

  // figure out what row and column we need from the array of data
  // NOTE: data is arranged from upper left to bottom right, so y is flipped

  // fractional pixel
  double u = (coord.lng() - lon) * (HGT_DIM - 1);
  double v = (1.0 - (coord.lat() - lat)) * (HGT_DIM - 1);

  return tile.get(u, v);
}

double sample::get(const midgard::PointLL& coord) {
  tile_data tile;
  return get(coord, tile);
}

std::vector<double> sample::get_all(std::span<const midgard::PointLL> coords) {
  std::vector<double> values;
  values.reserve(coords.size());

  tile_data tile;
  for (const auto& coord : coords) {
    values.emplace_back(get(coord, tile));
  }

  return values;
}

bool sample::store(const std::string& elev, const std::vector<char>& raw_data) {
  // data_source never changes so we do not lock it. it is set only in sample constructor

  std::filesystem::path fpath{cache_->data_source + elev};
  if (std::filesystem::exists(fpath))
    return true;

  auto data = parse_hgt_name(elev);
  if (!data || data->second == format_t::UNKNOWN)
    return false;
  if (data->second == format_t::RAW && raw_data.size() != HGT_BYTES)
    return false;

  // thread-safe by implementation
  return filesystem_utils::save(fpath, raw_data);
}

bool sample::fetch(uint16_t index) {
  if (!remote_loader_)
    return false;

  auto elev = get_hgt_file_name(index);
  // we assume that tile_url already has valid format
  // and no additional '/' needed
  auto uri = baldr::make_single_point_url(url_, elev.substr(1), remote_path_);

  LOG_INFO("Start loading data from remote server address: " + uri);
  auto result = remote_loader_->get(uri);

  if (result.status_ != baldr::tile_getter_t::status_code_t::SUCCESS) {
    LOG_WARN("Fail to load data from remote server address: " + uri);
    return false;
  }

  if (!store(elev, result.bytes_)) {
    LOG_WARN("Fail to save data loaded from remote server address: " + uri);
    return false;
  }

  LOG_INFO("Data loaded from remote server address: " + uri);
  return true;
}

uint16_t sample::get_tile_index(const midgard::PointLL& coord) {
  auto lon = std::floor(coord.lng());
  auto lat = std::floor(coord.lat());
  return static_cast<uint16_t>(lat + 90) * 360 + static_cast<uint16_t>(lon + 180);
}

void sample::add_single_tile(const std::string& path) {
  cache_->files[0] = {path, format_t::RAW};
}

std::string get_hgt_file_name(uint16_t index) {
  auto x = (index % 360) - 180;
  auto y = (index / 360) - 90;

  std::string name(y < 0 ? "/S" : "/N");
  y = std::abs(y);
  if (y < 10) {
    name.push_back('0');
  }
  name.append(std::to_string(y));
  name.append(name);

  name.append(x < 0 ? "W" : "E");
  x = std::abs(x);
  if (x < 100) {
    name.push_back('0');
  }
  if (x < 10) {
    name.push_back('0');
  }
  name.append(std::to_string(x));
  name.append(".hgt");

  return name;
}

// we don't need lock as this method is called in constructor only
void sample::cache_initialisation(const std::string& data_source) {
  cache_ = std::make_unique<cache_t>();
  cache_->data_source = data_source;

  // messy but needed
  while (cache_->data_source.size() &&
         cache_->data_source.back() == std::filesystem::path::preferred_separator) {
    cache_->data_source.pop_back();
  }

  const auto data_path = std::filesystem::path{cache_->data_source};

  // If data_source is empty, do not allocate/resize mapped cache.
  if (cache_->data_source.empty() || !std::filesystem::is_directory(data_path)) {
    LOG_DEBUG("No elevation data_source was provided");
    return;
  }

  // check the directory for files that look like what we need
  for (const auto& f : std::filesystem::recursive_directory_iterator(cache_->data_source)) {
    if (!f.is_regular_file())
      continue;
    // make sure its a valid index
    // TODO(nils): make this all based on filesystem::path instead of string
    const auto fp_str = f.path().string();
    auto data = parse_hgt_name(fp_str);
    if (!data || data->second == format_t::UNKNOWN) {
      continue;
    }
    if (data->second == format_t::RAW && file_size(fp_str) != HGT_BYTES) {
      LOG_WARN("Corrupt elevation data: " + fp_str);
      continue;
    }
    cache_->files.try_emplace(data->first, hgt_file{fp_str, data->second});
  }
}

double get_no_data_value() {
  return NO_DATA_VALUE;
}

} // namespace skadi
} // namespace valhalla
