#ifndef __VALHALLA_SAMPLE_H__
#define __VALHALLA_SAMPLE_H__

#include <valhalla/baldr/tilegetter.h>
#include <valhalla/midgard/pointll.h>

#include <boost/property_tree/ptree_fwd.hpp>

#include <span>
#include <string>
#include <vector>

namespace valhalla {
namespace skadi {

struct cache_t;
class tile_data;

class sample {
public:
  // non-default-constructable and non-copyable
  sample() = delete;
  sample(sample&&) = delete;
  sample& operator=(sample&&) = delete;
  sample(const sample&) = delete;
  sample& operator=(const sample&) = delete;

  /**
   * @brief Constructor
   * @param[in] config  Configuration settings
   */
  sample(const boost::property_tree::ptree& config);

  /// TODO(neyromancer): combine both constructors in one with config as an input parameter
  /// when valhalla_benchmark_skadi start using config instead of folder
  /**
   * @brief Constructor
   * @param[in] data_source  directory name of the datasource from which to sample
   */
  sample(const std::string& data_source);
  ~sample();

  /**
   * @brief Get a single sample from the datasource
   * @param coord  the single posting at which to sample the datasource
   */
  double get(const midgard::PointLL& coord);

  /**
   * @brief Get multiple samples from the datasource
   * @param coords  the list of postings at which to sample the datasource
   */
  std::vector<double> get_all(std::span<const midgard::PointLL> coords);

protected:
  /**
   * Get a single sample from the datasource
   * supplies the current tile - so if the same tile is requested in succession it does not have to
   * look up the tile in the cache.
   * @param coord  the single posting at which to sample the datasource
   * @param tile the tile pointer that may already contain a tile, output value
   * @return a single sample
   */
  double get(const midgard::PointLL& coord, tile_data& tile);

  /**
   * @return A tile index value from a coordinate
   */
  static uint16_t get_tile_index(const midgard::PointLL& coord);

  /**
   * @brief Adds single tile in cache. Used only in tests
   * @param path path to the tile
   */
  void add_single_tile(const std::string& path);

  /**
   * @brief Get a single sample from a remote source
   * @param[in] index tile index
   * @return
   *    true - in success case
   *    false - in fail case
   */
  bool fetch(uint16_t index);

  /**
   * @brief Store a fetched tile in local filesystem; false for a bad raw tile.
   * @param[in] path path to the tile
   * @param[in] raw_data Data to store.
   */
  bool store(const std::string& path, const std::vector<char>& raw_data);

  friend cache_t;
  std::unique_ptr<cache_t> cache_;

  std::string url_;
  std::unique_ptr<baldr::tile_getter_t> remote_loader_;
  // This parameter is used only in tests
  std::string remote_path_;

private:
  /**
   * @brief used to warm cache
   * @param[in] source_path File local storage directory.
   */
  void cache_initialisation(const std::string& source_path);
};

/**
 * @return The file name of a tile for a given index
 */
std::string get_hgt_file_name(uint16_t index);

/**
 * @return the no data value for this data source
 */
double get_no_data_value();

} // namespace skadi
} // namespace valhalla

#endif //__VALHALLA_SAMPLE_H__
