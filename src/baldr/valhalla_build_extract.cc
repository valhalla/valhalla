#include "argparse_utils.h"
#include "baldr/graphid.h"
#include "baldr/rapidjson_utils.h"
#include "baldr/tile_extract.h"
#include "baldr/tilehierarchy.h"
#include "midgard/aabb2.h"
#include "midgard/logging.h"
#include "midgard/pointll.h"
#ifdef ENABLE_HTTP
#include "baldr/curler.h"
#endif

#include <boost/property_tree/ptree.hpp>
#include <cxxopts.hpp>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace vb = valhalla::baldr;
namespace vm = valhalla::midgard;

namespace {

constexpr char kGeofabrikIndexUrl[] = "https://download.geofabrik.de/index-v1.json";

using ring_t = std::vector<vm::PointLL>;

std::string to_lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
  return s;
}

std::string get_string(const rapidjson::Value& obj, const char* key) {
  auto it = obj.FindMember(key);
  return it != obj.MemberEnd() && it->value.IsString() ? it->value.GetString() : "";
}

ring_t parse_ring(const rapidjson::Value& coords) {
  ring_t ring;
  ring.reserve(coords.Size());
  for (const auto& coord : coords.GetArray()) {
    ring.emplace_back(coord[0].GetDouble(), coord[1].GetDouble());
  }
  return ring;
}

// outer rings of a (Multi)Polygon, holes are ignored
void parse_outer_rings(const rapidjson::Value& geometry, std::vector<ring_t>& rings) {
  const auto type = get_string(geometry, "type");
  const auto& coords = geometry["coordinates"];
  if (type == "Polygon") {
    rings.push_back(parse_ring(coords[0]));
  } else if (type == "MultiPolygon") {
    for (const auto& polygon : coords.GetArray()) {
      rings.push_back(parse_ring(polygon[0]));
    }
  }
}

std::vector<ring_t> rings_from_geojson_dir(const std::filesystem::path& dir) {
  std::vector<ring_t> rings;
  if (std::filesystem::is_directory(dir)) {
    for (const auto& entry : std::filesystem::directory_iterator(dir)) {
      if (entry.path().extension() != ".geojson") {
        continue;
      }
      std::ifstream in(entry.path());
      std::stringstream ss;
      ss << in.rdbuf();
      rapidjson::Document doc;
      doc.Parse(ss.str());
      if (doc.HasParseError() || !doc.IsObject() || !doc.HasMember("features")) {
        throw std::runtime_error("Not a GeoJSON FeatureCollection: " + entry.path().string());
      }
      for (const auto& feature : doc["features"].GetArray()) {
        parse_outer_rings(feature["geometry"], rings);
      }
    }
  }
  if (rings.empty()) {
    throw std::runtime_error("No (Multi)Polygons found in GeoJSON files in " + dir.string());
  }
  return rings;
}

rapidjson::Document fetch_geofabrik_index() {
#ifdef ENABLE_HTTP
  LOG_INFO("Fetching Geofabrik index from {}", kGeofabrikIndexUrl);
  vb::curler_t curler(std::string("valhalla_build_extract/") + VALHALLA_VERSION, "");
  auto response = curler.get(kGeofabrikIndexUrl, false, nullptr, 0, 0);
  if (response.http_code_ != 200) {
    throw std::runtime_error("Could not fetch Geofabrik index, HTTP status " +
                             std::to_string(response.http_code_));
  }
  rapidjson::Document doc;
  doc.Parse(response.bytes_.data(), response.bytes_.size());
  if (doc.HasParseError() || !doc.IsObject() || !doc.HasMember("features")) {
    throw std::runtime_error("Could not parse Geofabrik index");
  }
  return doc;
#else
  throw std::runtime_error("--region requires valhalla to be built with ENABLE_HTTP");
#endif
}

// matches "switzerland", "Switzerland" or "europe/switzerland"
const rapidjson::Value& find_geofabrik_region(const rapidjson::Document& index,
                                              const std::string& query) {
  const auto needle = to_lower(query);
  for (const auto& feature : index["features"].GetArray()) {
    const auto& props = feature["properties"];
    const auto id = to_lower(get_string(props, "id"));
    if (needle == id || needle == to_lower(get_string(props, "name")) ||
        needle == to_lower(get_string(props, "parent")) + "/" + id) {
      return feature;
    }
  }
  throw std::runtime_error("Region '" + query +
                           "' not found. Use '--region list' to see available regions.");
}

void list_geofabrik_regions(const rapidjson::Document& index) {
  std::map<std::string, std::vector<std::pair<std::string, std::string>>> by_parent;
  for (const auto& feature : index["features"].GetArray()) {
    const auto& props = feature["properties"];
    by_parent[get_string(props, "parent")].emplace_back(get_string(props, "name"),
                                                        get_string(props, "id"));
  }
  for (auto& [parent, regions] : by_parent) {
    std::sort(regions.begin(), regions.end());
    std::cout << "\n" << (parent.empty() ? "(top-level)" : parent) << ":\n";
    for (const auto& [name, id] : regions) {
      std::cout << "  " << name << std::string(name.size() < 40 ? 40 - name.size() : 0, ' ') << " "
                << id << "\n";
    }
  }
}

std::vector<ring_t> rings_from_regions(const std::vector<std::string>& regions) {
  const auto index = fetch_geofabrik_index();
  std::vector<ring_t> rings;
  for (const auto& region : regions) {
    const auto& feature = find_geofabrik_region(index, region);
    const auto& props = feature["properties"];
    LOG_INFO("Using boundary for '{}' ({})", get_string(props, "name"), get_string(props, "id"));
    const auto num_rings = rings.size();
    parse_outer_rings(feature["geometry"], rings);
    if (rings.size() == num_rings) {
      throw std::runtime_error("Could not parse geometry for region '" + region + "'");
    }
  }
  return rings;
}

vm::AABB2<vm::PointLL> parse_bbox(const std::string& bbox_str) {
  std::vector<double> coords;
  std::stringstream ss(bbox_str);
  try {
    for (std::string token; std::getline(ss, token, ',');) {
      coords.push_back(std::stod(token));
    }
  } catch (const std::exception&) { coords.clear(); }
  if (coords.size() != 4) {
    throw std::runtime_error("BBOX " + bbox_str + " is not a comma-separated string of 4 numbers");
  }
  if (coords[0] >= coords[2] || coords[0] < -180 || coords[2] > 180 || coords[1] >= coords[3] ||
      coords[1] < -90 || coords[3] > 90) {
    throw std::runtime_error("BBOX invalid: " + bbox_str);
  }
  return {coords[0], coords[1], coords[2], coords[3]};
}

// candidate tiles on all levels, including transit
template <typename geom_t> void add_tile_ids(const geom_t& geom, std::vector<vb::GraphId>& ids) {
  for (uint8_t level = 0; level <= vb::TileHierarchy::GetTransitLevel().level; ++level) {
    const auto level_ids = vb::TileHierarchy::GetGraphIds(geom, level);
    ids.insert(ids.end(), level_ids.begin(), level_ids.end());
  }
}

} // namespace

int main(int argc, char** argv) {
  const auto program = std::filesystem::path(__FILE__).stem().string();

  // cxxopts takes "-10.5,..." for a (grouped) option, so negative coordinates need disguising
  std::vector<std::string> args(argv, argv + argc);
  for (auto& arg : args) {
    if (arg.size() > 1 && arg[0] == '-' && std::isdigit(static_cast<unsigned char>(arg[1]))) {
      arg.insert(0, " ");
    }
  }
  std::vector<char*> args_ptrs;
  for (auto& arg : args) {
    args_ptrs.push_back(arg.data());
  }

  boost::property_tree::ptree config;
  std::string extract_tar, bbox, geojson_dir;
  std::vector<std::string> regions;
  bool overwrite = false, with_traffic = false;
  try {
    // clang-format off
    cxxopts::Options options(
      program,
      program + " " + VALHALLA_PRINT_VERSION + "\n\n"
      "Builds a tar extract from the tiles in mjolnir.tile_dir to the path specified in "
      "mjolnir.tile_extract.\n");
    options.add_options()
      ("h,help", "Print this help message.")
      ("version", "Print the version of this software.")
      ("c,config", "Path to the json configuration file.", cxxopts::value<std::string>())
      ("i,inline-config", "Inline json config.", cxxopts::value<std::string>())
      ("e,extract-tar", "If specified, will build an extract from an existing tar file at "
       "'mjolnir.tile_extract' and save it to this specified path.", cxxopts::value<std::string>(extract_tar))
      ("O,overwrite", "Overwrites an output tar file", cxxopts::value<bool>(overwrite))
      ("t,with-traffic", "Flag to add a traffic.tar skeleton", cxxopts::value<bool>(with_traffic))
      ("b,bbox", "If specified, will only archive tiles which are intersecting this bbox. In "
       "'minx,miny,maxx,maxy' format.", cxxopts::value<std::string>(bbox))
      ("g,geojson-dir", "Directory with .geojson files whose (Multi)Polygons are used as input to "
       "tile intersection.", cxxopts::value<std::string>(geojson_dir))
      ("r,region", "Geofabrik region name or ID (e.g. 'switzerland', 'europe/france'). Pass multiple "
       "times to combine regions. Use '--region list' to show all available regions.",
       cxxopts::value<std::vector<std::string>>(regions))
      ("v,verbosity", "Kept for compatibility, logging is configured via the config's 'logging' "
       "section.");
    // clang-format on
    auto result = options.parse(static_cast<int>(args_ptrs.size()), args_ptrs.data());

    if (std::any_of(regions.begin(), regions.end(),
                    [](const auto& r) { return to_lower(r) == "list"; })) {
      list_geofabrik_regions(fetch_geofabrik_index());
      return EXIT_SUCCESS;
    }
    if (!parse_common_args(program, options, result, &config))
      return EXIT_SUCCESS;
    if ((!bbox.empty()) + (!geojson_dir.empty()) + (!regions.empty()) > 1) {
      throw cxxopts::exceptions::exception("--bbox, --geojson-dir and --region are exclusive");
    }
  } catch (cxxopts::exceptions::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  } catch (std::exception& e) {
    std::cerr << e.what() << std::endl;
    return EXIT_FAILURE;
  }

  try {
    const auto tile_extract = config.get<std::string>("mjolnir.tile_extract", "");
    const auto out_tar = extract_tar.empty() ? tile_extract : extract_tar;
    if (out_tar.empty()) {
      throw std::runtime_error(
          "No output file path specified in 'mjolnir.tile_extract' or --extract-tar.");
    }
    if (std::filesystem::exists(out_tar) && !overwrite) {
      throw std::runtime_error("File exists. Specify --overwrite to overwrite " + out_tar);
    }

    // prefer the tar file to extract from, fall back to the tile dir
    const auto tile_dir = config.get<std::string>("mjolnir.tile_dir", "");
    std::string source;
    if (!extract_tar.empty() && std::filesystem::is_regular_file(tile_extract)) {
      source = tile_extract;
    } else if (std::filesystem::is_directory(tile_dir)) {
      source = tile_dir;
    } else {
      throw std::runtime_error(
          "Can't find valid paths for 'mjolnir.tile_dir' or 'mjolnir.tile_extract'");
    }
    LOG_INFO("Using {} to extract tiles", source);

    std::vector<vb::GraphId> tile_ids;
    if (!bbox.empty()) {
      add_tile_ids(parse_bbox(bbox), tile_ids);
    } else if (!geojson_dir.empty() || !regions.empty()) {
      for (const auto& ring :
           !geojson_dir.empty() ? rings_from_geojson_dir(geojson_dir) : rings_from_regions(regions)) {
        add_tile_ids(ring, tile_ids);
      }
    }
    // a geometry not intersecting any tile must not fall back to all tiles
    if ((!bbox.empty() || !geojson_dir.empty() || !regions.empty()) && tile_ids.empty()) {
      throw std::runtime_error("The given geometry doesn't intersect any tile");
    }

    vb::build_tile_extract(source, out_tar, tile_ids);

    if (with_traffic) {
      auto traffic_tar = config.get<std::string>("mjolnir.traffic_extract", "");
      if (traffic_tar.empty()) {
        traffic_tar = (std::filesystem::path(out_tar).parent_path() / "traffic.tar").string();
      }
      vb::build_traffic_extract(out_tar, traffic_tar);
    }
  } catch (const std::exception& e) {
    LOG_ERROR(e.what());
    return EXIT_FAILURE;
  }

  return EXIT_SUCCESS;
}
