#include "skadi/sample.h"
#include "baldr/curl_tilegetter.h"
#include "hgt_source.h"

#include <boost/property_tree/ptree.hpp>

namespace valhalla {
namespace skadi {
namespace {

std::unique_ptr<baldr::curl_tile_getter_t> make_getter(const boost::property_tree::ptree& pt) {
  return std::make_unique<
      baldr::curl_tile_getter_t>(pt.get<size_t>("mjolnir.max_concurrent_reader_users", 1),
                                 pt.get<std::string>("mjolnir.user_agent", ""), false,
                                 pt.get<std::string>("additional_data.elevation_url_user_pw", ""));
}

} // namespace

std::unique_ptr<sample> sample::create(const boost::property_tree::ptree& pt) {
  const auto elevation = pt.get<std::string>("additional_data.elevation", "");
  const auto url = pt.get<std::string>("additional_data.elevation_url", "");
  return std::make_unique<hgt_source>(elevation, url.empty() ? nullptr : make_getter(pt), url);
}

std::unique_ptr<sample> sample::create(const std::string& data_source) {
  boost::property_tree::ptree pt;
  pt.put("additional_data.elevation", data_source);
  return create(pt);
}

} // namespace skadi
} // namespace valhalla
