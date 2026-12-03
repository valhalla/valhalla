file(GLOB headers ${VALHALLA_SOURCE_DIR}/valhalla/skadi/*.h)

set(sources
  hgt_source.cc
  hgt_source.h
  lru_cache.h
  sample.cc
  util.cc)

# PMTiles elevation is Terrarium WebP only
if(webp_target)
  list(APPEND sources pmtiles.cc pmtiles.h pmtiles_source.cc pmtiles_source.h)
endif()

valhalla_module(NAME skadi
  SOURCES
    ${sources}
  HEADERS
    ${headers}
  INCLUDE_DIRECTORIES
    PUBLIC
      ${VALHALLA_SOURCE_DIR}
      ${VALHALLA_SOURCE_DIR}/valhalla
  SYSTEM_INCLUDE_DIRECTORIES
    PUBLIC
      $<$<BOOL:${WIN32}>:${dirent_include_dir}>
  DEPENDS
    valhalla::baldr
    Boost::boost
    PkgConfig::ZLIB
    ${lz4_target}
    ${webp_target})
