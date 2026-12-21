#ifndef __VALHALLA_SAMPLE_H__
#define __VALHALLA_SAMPLE_H__

#include <valhalla/midgard/pointll.h>

#include <boost/property_tree/ptree_fwd.hpp>

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace valhalla {
namespace skadi {

// elevation of a point without data
constexpr double kNoDataValue = -32768;
// highest PMTiles zoom sampled unless `additional_data.elevation_max_zoom` sets another
constexpr uint8_t kDefaultElevationMaxZoom = 13;

// Elevation at points; implementations are thread-safe
class sample {
public:
  /**
   * @brief HGT or PMTiles elevation from `additional_data.elevation` and `elevation_url`, local or
   * remote; throws on a bad PMTiles source
   * @param[in] config  Configuration settings
   */
  static std::unique_ptr<sample> create(const boost::property_tree::ptree& config);

  /**
   * @param[in] data_source  HGT directory or `.pmtiles` file from which to sample
   * @param[in] max_zoom     highest zoom of a `.pmtiles` file to sample
   */
  static std::unique_ptr<sample> create(const std::string& data_source,
                                        uint8_t max_zoom = kDefaultElevationMaxZoom);

  virtual ~sample() = default;

  /**
   * @brief Get a single sample from the datasource, kNoDataValue where it has none
   * @param coord  the single posting at which to sample the datasource
   */
  virtual double get(const midgard::PointLL& coord) = 0;

  /**
   * @brief Get multiple samples from the datasource, see get()
   * @param coords  the list of postings at which to sample the datasource
   */
  virtual std::vector<double> get_all(std::span<const midgard::PointLL> coords) = 0;
};

} // namespace skadi
} // namespace valhalla

#endif //__VALHALLA_SAMPLE_H__
