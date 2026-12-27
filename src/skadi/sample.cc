#include "skadi/sample.h"
#include "baldr/curl_tilegetter.h"
#include "hgt_source.h"
#include "midgard/logging.h"
#ifdef ENABLE_WEBP
#include "pmtiles_source.h"
#endif

#include <boost/property_tree/ptree.hpp>

#include <filesystem>
#include <stdexcept>

namespace valhalla {
namespace skadi {
namespace {

std::unique_ptr<baldr::curl_tile_getter_t> make_getter(const boost::property_tree::ptree& pt) {
  return std::make_unique<
      baldr::curl_tile_getter_t>(pt.get<size_t>("mjolnir.max_concurrent_reader_users", 1),
                                 pt.get<std::string>("mjolnir.user_agent", ""), false,
                                 pt.get<std::string>("additional_data.elevation_url_user_pw", ""));
}

#ifdef ENABLE_WEBP
std::unique_ptr<sample> open_pmtiles(std::unique_ptr<byte_reader> reader,
                                     const std::string& source,
                                     size_t cache_bytes,
                                     uint8_t max_zoom) {
  auto pmtiles = std::make_unique<pmtiles_source>(std::move(reader), cache_bytes, max_zoom);
  LOG_INFO("Elevation from PMTiles {}: zooms {}-{}, sampling up to {}", source,
           int(pmtiles->header().min_zoom), int(pmtiles->header().max_zoom),
           int(pmtiles->max_zoom()));
  return pmtiles;
}
#endif

} // namespace

std::unique_ptr<sample> sample::create(const boost::property_tree::ptree& pt) {
  const auto elevation = pt.get<std::string>("additional_data.elevation", "");
  const auto url = pt.get<std::string>("additional_data.elevation_url", "");
  const auto max_zoom =
      pt.get<uint8_t>("additional_data.elevation_max_zoom", kDefaultElevationMaxZoom);
  const auto cache_bytes =
      pt.get<size_t>("additional_data.elevation_cache_size", kDefaultElevationCacheSize);
  const bool pmtiles_file = elevation.ends_with(".pmtiles");
  // a URL with {tilePath} fetches HGT cells, one without it is a PMTiles archive
  const bool pmtiles_url = !url.empty() && url.find("{tilePath}") == std::string::npos;

  if (!pmtiles_file && !pmtiles_url) {
    return std::make_unique<hgt_source>(elevation, url.empty() ? nullptr : make_getter(pt), url,
                                        cache_bytes);
  }

#ifdef ENABLE_WEBP
  if (pmtiles_file && std::filesystem::is_regular_file(elevation)) {
    return open_pmtiles(std::make_unique<mmap_reader>(elevation), elevation, cache_bytes, max_zoom);
  }
  if (pmtiles_url) {
    return open_pmtiles(std::make_unique<range_reader>(make_getter(pt), url), url, cache_bytes,
                        max_zoom);
  }
  throw std::runtime_error("PMTiles elevation archive " + elevation + " does not exist");
#else
  throw std::runtime_error("PMTiles elevation needs Valhalla built with WebP support (ENABLE_WEBP)");
#endif
}

} // namespace skadi
} // namespace valhalla
