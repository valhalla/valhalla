#include "baldr/tarindex.h"
#include "baldr/tile_extract.h"
#include "module.h"

#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
namespace vb = valhalla::baldr;

namespace pyvalhalla::baldr::utils {

void init_tile_extract(nb::module_& m) {
  m.attr("TAR_INDEX_FILE") = std::string(vb::kTarIndexFile);
  m.attr("TAR_INDEX_ENTRY_SIZE") = sizeof(vb::TarIndexEntry);

  m.def("list_tiles", &vb::list_tiles, nb::arg("tile_source"),
        nb::call_guard<nb::gil_scoped_release>(),
        "List the uncompressed (.gph) tiles of a tile directory or tile tar extract.\n\n"
        ":param tile_source: A tile directory or a tile tar extract.\n"
        ":returns: The tile GraphIds, sorted by level and tile index.");

  m.def("build_tile_extract", &vb::build_tile_extract, nb::arg("tile_source"),
        nb::arg("tile_extract"), nb::arg("tile_ids") = std::vector<vb::GraphId>{},
        nb::call_guard<nb::gil_scoped_release>(),
        "Write a tile tar extract: index.bin as the first member, followed by the tiles.\n\n"
        ":param tile_source: A tile directory or a tile tar extract.\n"
        ":param tile_extract: The tar to (over)write in place, must not be tile_source.\n"
        ":param tile_ids: Tiles to include, all if empty. Tiles which aren't in the source are\n"
        "    skipped, so e.g. get_tile_ids_from_ring() results can be passed as is.\n"
        ":returns: The number of tiles written.\n"
        ":raises RuntimeError: No tile was selected or the source/target can't be accessed.");

  m.def("build_traffic_extract", &vb::build_traffic_extract, nb::arg("tile_source"),
        nb::arg("traffic_extract"), nb::arg("tile_ids") = std::vector<vb::GraphId>{},
        nb::call_guard<nb::gil_scoped_release>(),
        "Write a live traffic tar extract with one empty traffic tile per graph tile.\n\n"
        ":param tile_source: A tile directory or a tile tar extract.\n"
        ":param traffic_extract: The tar to (over)write in place, must not be tile_source.\n"
        ":param tile_ids: Tiles to include, same semantics as for build_tile_extract().\n"
        ":returns: The number of traffic tiles written.\n"
        ":raises RuntimeError: No tile was selected or the source/target can't be accessed.");
}

} // namespace pyvalhalla::baldr::utils
