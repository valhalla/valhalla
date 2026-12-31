cmake_minimum_required(VERSION 3.15 FATAL_ERROR)
project(valhalla LANGUAGES CXX C)

# ensure build-tree executables find the local libvalhalla.so
# use RPATH (not RUNPATH) so it takes precedence over system ldconfig cache
set(CMAKE_BUILD_RPATH "${CMAKE_BINARY_DIR}/src")
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_link_options("-Wl,--disable-new-dtags")
endif()

if(WIN32)
  # posix-semantics rename (Win10 1709+) is required; exercise exactly what rename_replace uses
  # (the enum value, both flags, and the FILE_RENAME_INFO::Flags member) so a too-old SDK or a
  # too-low _WIN32_WINNT both fail here rather than deep in the build
  include(CheckCXXSourceCompiles)
  check_cxx_source_compiles(
    "#include <windows.h>\nint main() {\n  FILE_RENAME_INFO i{};\n  i.Flags = FILE_RENAME_FLAG_REPLACE_IF_EXISTS | FILE_RENAME_FLAG_POSIX_SEMANTICS;\n  (void)FileRenameInfoEx; return 0;\n}"
    HAVE_FILE_RENAME_INFO_EX)
  if(NOT HAVE_FILE_RENAME_INFO_EX)
    message(FATAL_ERROR "Valhalla on Windows needs a Windows 10 1709 SDK or newer (posix-semantics rename)")
  endif()

  # /Z7 (embedded debug info) instead of /Zi: no mspdbsrv serialization under Ninja, sccache-friendly
  if(POLICY CMP0141)
    cmake_policy(SET CMP0141 NEW)
    set(CMAKE_MSVC_DEBUG_INFORMATION_FORMAT "$<$<CONFIG:Debug,RelWithDebInfo>:Embedded>")
  endif()
endif()

# MSVC reads BOM-less sources as the ANSI codepage, which mangles non-ASCII U"" literals
if(MSVC)
  add_compile_options(/utf-8)
endif()

include(FindPkgConfig)
include(GNUInstallDirs)

set(VALHALLA_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR})
set(VALHALLA_BUILD_DIR ${CMAKE_CURRENT_BINARY_DIR})
list(INSERT CMAKE_MODULE_PATH 0 ${VALHALLA_SOURCE_DIR}/cmake)

set(CMAKE_CXX_STANDARD 20 CACHE STRING "C++ language version to use (default is 20)")
option(ENABLE_TOOLS "Enable Valhalla tools" ON)
option(ENABLE_DATA_TOOLS "Enable Valhalla data tools" ON)
option(ENABLE_SERVICES "Enable Valhalla services" ON)
option(ENABLE_HTTP "Enable the use of CURL" ON)
option(ENABLE_PYTHON_BINDINGS "Enable Python bindings" ON)
option(ENABLE_NODE_BINDINGS "Enable Node.js bindings" OFF)
option(ENABLE_CCACHE "Speed up incremental rebuilds via ccache" ON)
option(ENABLE_COVERAGE "Build with coverage instrumentalisation" OFF)
option(ENABLE_COMPILER_WARNINGS "Build with compiler warnings" OFF)
option(ENABLE_SANITIZERS "Use all the integrated sanitizers for Debug build" OFF)
option(ENABLE_ADDRESS_SANITIZER "Use memory sanitizer for Debug build" OFF)
option(ENABLE_UNDEFINED_SANITIZER "Use UB sanitizer for Debug build" OFF)
option(ENABLE_TESTS "Enable Valhalla tests" ON)
option(ENABLE_WERROR "Convert compiler warnings to errors. Requires ENABLE_COMPILER_WARNINGS=ON to take effect" OFF)
option(ENABLE_THREAD_SAFE_TILE_REF_COUNT "If ON uses shared_ptr as tile reference(i.e. it is thread safe)" OFF)
option(ENABLE_SINGLE_FILES_WERROR "Convert compiler warnings to errors for single files" ON)
option(PREFER_EXTERNAL_DEPS "Whether to use internally vendored headers or find the equivalent external package" OFF)
# useful to workaround issues likes this https://stackoverflow.com/questions/24078873/cmake-generated-xcode-project-wont-compile
option(ENABLE_STATIC_LIBRARY_MODULES "If ON builds Valhalla modules as STATIC library targets" OFF)
option(ENABLE_GEOTIFF "Whether to include libgeotiff; currently only used for raster serialization of isotile grid" ON)
option(ENABLE_LZ4 "Enable LZ4 decompression support for elevation tiles and OSM PBF files" ON)
option(ENABLE_WEBP "Enable WebP decoding of Terrarium elevation tiles from PMTiles archives" ON)
option(ENABLE_OS_TZDB "Use the OS timezone database (zoneinfo) at runtime instead of the vendored tzdata" OFF)
option(INSTALL_TEST_LIB "Install Valhalla's own test lib" OFF)

if(ENABLE_OS_TZDB AND WIN32)
  message(FATAL_ERROR "ENABLE_OS_TZDB is not supported on Windows")
endif()

set(LOGGING_LEVEL "" CACHE STRING "Logging level, default is INFO")
set_property(CACHE LOGGING_LEVEL PROPERTY STRINGS "NONE;ALL;ERROR;WARN;INFO;DEBUG;TRACE")
set_property(GLOBAL PROPERTY USE_FOLDERS ON)

set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(THREADS_PREFER_PTHREAD_FLAG ON)

# colorize output
include(CheckCXXCompilerFlag)
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fcolor-diagnostics")
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU")
  check_cxx_compiler_flag("-fdiagnostics-color=auto" HAS_COLOR_FLAG)
  if(HAS_COLOR_FLAG)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${COLOR_FLAG}")
  endif()
endif()

# Explicitly set the build type to Release if no other type is specified
# on the command line.  Without this, cmake defaults to an unoptimized,
# non-debug build, which almost nobody wants.
get_property(isMultiConfig GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)

if(isMultiConfig)
    message(STATUS "Multi-config generator detected (${CMAKE_GENERATOR}) — skipping CMAKE_BUILD_TYPE checks.")
else()
  # CMAKE_BUILD_TYPE is only relevant for single-configuration generators.
  if(NOT CMAKE_BUILD_TYPE)
    message(STATUS "No build type specified, defaulting to Release")
    set(CMAKE_BUILD_TYPE Release)
  endif()

  if(CMAKE_BUILD_TYPE STREQUAL Debug)
    message(STATUS "Configuring in debug mode")
  elseif(CMAKE_BUILD_TYPE STREQUAL Release)
    message(STATUS "Configuring in release mode")
  elseif(CMAKE_BUILD_TYPE STREQUAL RelWithDebInfo)
    message(STATUS "Configuring in release mode with debug symbols")
  elseif(CMAKE_BUILD_TYPE STREQUAL MinRelSize)
    message(STATUS "Configuring in release mode with minimized size")
  elseif(CMAKE_BUILD_TYPE STREQUAL None)
    message(STATUS "Configuring without a mode, no optimization flags will be set")
  else()
    message(FATAL_ERROR "Unrecognized build type. Use one of Debug, Release, RelWithDebInfo, MinRelSize, None")
  endif()
endif()

if(ENABLE_CCACHE AND (CMAKE_CXX_COMPILER_ID MATCHES "Clang" OR CMAKE_CXX_COMPILER_ID MATCHES "GNU"))
  find_program(CCACHE_FOUND ccache)
  if(CCACHE_FOUND)
    message(STATUS "Using ccache to speed up incremental builds")
    set_property(GLOBAL PROPERTY RULE_LAUNCH_COMPILE ccache)
    set_property(GLOBAL PROPERTY RULE_LAUNCH_LINK ccache)
    set(ENV{CCACHE_CPP2} "true")
  endif()
endif()

include(ValhallaSanitizerOptions)
include(ValhallaSourceGroups)

# We use pkg-config for (almost) all dependencies:
# - CMake Find* modules are versioned with CMake, not the packages, see protobuf > 21.12
# - it's more trivial to use custom installations via PKG_CONFIG_PATH env var
pkg_check_modules(ZLIB REQUIRED IMPORTED_TARGET zlib)

# cURL
set(curl_target "")
if (ENABLE_HTTP)
  pkg_check_modules(CURL REQUIRED IMPORTED_TARGET libcurl)
  if (CURL_FOUND)
    target_compile_definitions(PkgConfig::CURL INTERFACE ENABLE_HTTP)
    set(curl_target PkgConfig::CURL)
  else()
    message(FATAL_ERROR "ENABLE_HTTP=ON, but cURL not found...")
  endif()
endif()

# prefer CONFIG mode over MODULE mode, which versions configuration on the package, not CMake
# NOTE: this is only supported for cmake >= 3.15, but shouldn't be a problem in real life
set(CMAKE_FIND_PACKAGE_PREFER_CONFIG ON)

# Boost has no .pc file..
find_package(Boost 1.71 REQUIRED)
add_definitions(-DBOOST_NO_CXX11_SCOPED_ENUMS)
add_definitions(-DBOOST_ALLOW_DEPRECATED_HEADERS)
add_definitions(-DBOOST_BIND_GLOBAL_PLACEHOLDERS)

find_package(PkgConfig REQUIRED)
find_package(Threads REQUIRED)

# resolve vendored libraries
set(date_include_dir ${VALHALLA_SOURCE_DIR}/third_party/date/include)
set(rapidjson_include_dir ${VALHALLA_SOURCE_DIR}/third_party/rapidjson/include)
set(unordered_dense_include_dir ${VALHALLA_SOURCE_DIR}/third_party/unordered_dense/include)
set(cxxopts_include_dir ${VALHALLA_SOURCE_DIR}/third_party/cxxopts/include)
set(libosmium_include_dirs ${VALHALLA_SOURCE_DIR}/third_party/libosmium/include ${VALHALLA_SOURCE_DIR}/third_party/protozero/include)
set(vtzero_include_dirs ${VALHALLA_SOURCE_DIR}/third_party/vtzero/include ${VALHALLA_SOURCE_DIR}/third_party/protozero/include)
set(dirent_include_dir ${VALHALLA_SOURCE_DIR}/third_party/dirent/include)
set(flatbush_include_dir ${VALHALLA_SOURCE_DIR}/third_party/flatbush)
# we want to use stable unicode tables, don't override with system ones
set(utf8proc_include_dir ${VALHALLA_SOURCE_DIR}/third_party/utf8proc)

if (PREFER_EXTERNAL_DEPS)
  # date
  # with ENABLE_OS_TZDB we link the system's compiled tz lib, otherwise our tz_alt.cpp
  # needs tz_private.h, which e.g. arch linux doesn't distribute
  find_package(date QUIET)
  if (date_FOUND)
    get_target_property(temp_date_include_dir date::date INTERFACE_INCLUDE_DIRECTORIES)
    if (ENABLE_OS_TZDB)
      set(temp_date_tz_defs "")
      if (TARGET date::date-tz)
        get_target_property(temp_date_tz_defs date::date-tz INTERFACE_COMPILE_DEFINITIONS)
      endif()
      if ("USE_OS_TZDB=1" IN_LIST temp_date_tz_defs)
        set(date_include_dir ${temp_date_include_dir})
        set(date_tz_target date::date-tz)
      else()
        message(WARNING "No date::date-tz built with USE_SYSTEM_TZ_DB found, using vendored date...")
      endif()
    elseif (EXISTS ${temp_date_include_dir}/date/tz_private.h)
      set(date_include_dir ${temp_date_include_dir})
    else()
      message(WARNING "Couldn't find date/tz_private.h in ${temp_date_include_dir}, using vendored date...")
    endif()
  else()
    message(WARNING "No date found in ${temp_date_include_dir}, using vendored date...")
  endif()
  # rapidjson
  find_package(RapidJSON)
  if (RapidJSON_FOUND)
    # couldn't figure out how to get the includedir without this
    find_path(RapidJSON_INCLUDE_DIR NAMES rapidjson/rapidjson.h)
    set(rapidjson_include_dir ${RapidJSON_INCLUDE_DIR})
  else()
    message(WARNING "No RapidJSON found in system libraries, using vendored RapidJSON...")
  endif()
  # ankerl/unordered_dense
  find_package(unordered_dense QUIET)
  if (unordered_dense_FOUND)
    get_target_property(unordered_dense_include_dir unordered_dense::unordered_dense INTERFACE_INCLUDE_DIRECTORIES)
  else()
    message(WARNING "No ankerl/unordered_dense found in system libraries, using vendored ankerl/unordered_dense...")
  endif()
  # cxxopts
  find_package(cxxopts QUIET)
  if (cxxopts_FOUND)
    get_target_property(cxxopts_include_dir cxxopts::cxxopts INTERFACE_INCLUDE_DIRECTORIES)
  else()
    message(WARNING "No cxxopts found in system libraries, using vendored cxxopts...")
  endif()
  # protozero is needed for libosmium & vtzero
  find_path(PROTOZERO_INCLUDE_DIRS "protozero/version.hpp")
  # libosmium
  find_path(OSMIUM_INCLUDE_DIRS "osmium/version.hpp")
  if (NOT OSMIUM_INCLUDE_DIRS OR NOT PROTOZERO_INCLUDE_DIRS)
    message(WARNING "libosmium or protozero not found in system libraries, using vendored libosmium and protozero...")
  else()
    set(libosmium_include_dirs ${OSMIUM_INCLUDE_DIRS} ${PROTOZERO_INCLUDE_DIRS})
  endif()
  # vtzero
  find_path(VTZERO_INCLUDE_DIRS "vtzero/version.hpp")
  if (NOT VTZERO_INCLUDE_DIRS OR NOT PROTOZERO_INCLUDE_DIRS)
    message(WARNING "No vtzero or protozero found in system libraries, using vendored vtzero and protozero...")
  else()
    set(vtzero_include_dirs ${VTZERO_INCLUDE_DIRS} ${PROTOZERO_INCLUDE_DIRS})
  endif()
  # dirent
  if (WIN32)
    find_path(DIRENT_INCLUDE_DIRS dirent.h)
    if (NOT DIRENT_INCLUDE_DIRS)
      message(WARNING "No dirent.h found in system headers, using vendored dirent.h...")
    else()
      set(dirent_include_dir ${DIRENT_INCLUDE_DIRS})
    endif()
  endif()
  # flatbush
  find_path(FLATBUSH_INCLUDE_DIRS "flatbush.h")
  if (NOT FLATBUSH_INCLUDE_DIRS)
    message(WARNING "No flatbush found in system libraries, using vendored flatbush...")
  else()
    set(flatbush_include_dirs ${FLATBUSH_INCLUDE_DIRS})
  endif()
endif()

# Protobuf is non-trivial to include via pkg-config, pkg_check_modules has no way to check
# for protoc location in a platform agnostic manner
# newer protobuf versions require a compat bool
set(protobuf_MODULE_COMPATIBLE ON CACHE BOOL "")
find_package(Protobuf REQUIRED)
# and turn it off again
message(STATUS "Using protoc from ${Protobuf_PROTOC_EXECUTABLE}")
message(STATUS "Using pbf headers from ${Protobuf_INCLUDE_DIRS}")
message(STATUS "Using pbf libs from ${PROTOBUF_LIBRARIES}")
if(TARGET protobuf::libprotobuf-lite)
  message(STATUS "Using pbf-lite")
endif()
if(TARGET protobuf::libprotobuf-lite)
  set(valhalla_protobuf_targets protobuf::libprotobuf-lite)
elseif(TARGET protobuf::libprotobuf)
  set(valhalla_protobuf_targets protobuf::libprotobuf)
else()
  message(FATAL_ERROR "Required target protobuf::libprotobuf-lite or protobuf::libprotobuf is not defined")
endif()

# unless you said you didnt want gdal we try to turn it on, if we cant we tell you
# we don't need it to build tiles (yet)
set(GTIFF_TARGETS "")
if (ENABLE_GEOTIFF AND (ENABLE_SERVICES OR ENABLE_TOOLS OR ENABLE_PYTHON_BINDINGS OR ENABLE_NODE_BINDINGS))
  find_package(TIFF)
  find_package(GeoTIFF)
  # libtiff >= 4.7 ships a cmake config whose target is TIFF::tiff, not the module's TIFF::TIFF
  if (TIFF_FOUND AND NOT TARGET TIFF::TIFF AND TARGET TIFF::tiff)
    add_library(TIFF::TIFF INTERFACE IMPORTED)
    set_target_properties(TIFF::TIFF PROPERTIES INTERFACE_LINK_LIBRARIES TIFF::tiff)
  endif()
  if (GeoTIFF_FOUND AND TIFF_FOUND)
    add_compile_definitions(ENABLE_GEOTIFF)
    set(GTIFF_TARGETS TIFF::TIFF geotiff_library)
    message(STATUS "libgeotiff support is enabled")
  else()
    message(WARNING "Unable to enable libgeotiff support")
  endif()
endif()

set(lz4_target "")
if (ENABLE_LZ4)
  pkg_check_modules(LZ4 IMPORTED_TARGET liblz4)
  if (LZ4_FOUND)
    target_compile_definitions(PkgConfig::LZ4 INTERFACE ENABLE_LZ4)
    set(lz4_target PkgConfig::LZ4)
  else()
    message(WARNING "Unable to enable liblz4 support")
  endif()
endif()

set(webp_target "")
if (ENABLE_WEBP)
  pkg_check_modules(WEBP IMPORTED_TARGET libwebp)
  if (WEBP_FOUND)
    target_compile_definitions(PkgConfig::WEBP INTERFACE ENABLE_WEBP)
    set(webp_target PkgConfig::WEBP)
  else()
    message(WARNING "Unable to enable libwebp support")
  endif()
endif()

set(CMAKE_FIND_PACKAGE_PREFER_CONFIG OFF)

# libprime_server: prefer the CMake config (>=0.11.0) so transitive deps come through
# as proper imported targets; fall back to pkg-config for older installs.
set(libprime_server_targets "")
if(ENABLE_SERVICES)
  find_package(libprime_server 0.11.0 CONFIG QUIET)
  if(libprime_server_FOUND)
    set(libprime_server_targets libprime_server::prime_server)
  else()
    pkg_check_modules(libprime_server IMPORTED_TARGET libprime_server>=0.6.3)
    if(libprime_server_FOUND)
      set(libprime_server_targets PkgConfig::libprime_server)
    else()
      set(ENABLE_SERVICES OFF)
      message(FATAL_ERROR "ENABLE_SERVICES=ON but prime_server not found...")
    endif()
  endif()
  if(libprime_server_targets)
    get_target_property(_prime_server_inc ${libprime_server_targets} INTERFACE_INCLUDE_DIRECTORIES)
    if(_prime_server_inc)
      include_directories(SYSTEM ${_prime_server_inc})
    endif()
  endif()
  add_compile_definitions(ENABLE_SERVICES)
endif()


## Mjolnir and associated executables
if(ENABLE_DATA_TOOLS)
  add_compile_definitions(DATA_TOOLS)
  # keep sqlite3 with cmake find_package(), as OSX needs our own FindSqlite3.cmake
  # otherwise the system sqlite3 is found which doesn't allow for spatialite
  find_package(SQLite3 REQUIRED)
  pkg_check_modules(SpatiaLite REQUIRED IMPORTED_TARGET spatialite)
  # make sure we can build tz.sqlite
  find_program(SPATIALITE_TOOL_EXECUTABLE NAMES spatialite_tool)
  find_program(SPATIALITE_EXECUTABLE NAMES spatialite)
  if(NOT SPATIALITE_TOOL_EXECUTABLE OR NOT SPATIALITE_EXECUTABLE)
    message(FATAL_ERROR "spatialite-tools not found: need both 'spatialite_tool' and 'spatialite', install the correct package for your system.")
  endif()
  pkg_check_modules(LuaJIT REQUIRED IMPORTED_TARGET luajit)
  pkg_check_modules(GEOS REQUIRED IMPORTED_TARGET geos)
  pkg_check_modules(OPENSSL REQUIRED IMPORTED_TARGET openssl)
  pkg_check_modules(EXPAT IMPORTED_TARGET expat)
endif()

if (ENABLE_THREAD_SAFE_TILE_REF_COUNT)
 add_definitions(-DENABLE_THREAD_SAFE_TILE_REF_COUNT)
endif ()

## libvalhalla
add_subdirectory(src)

if(ENABLE_NODE_BINDINGS)
  add_subdirectory(src/bindings/nodejs)
endif()

## Executable targets

## Valhalla programs
set(valhalla_programs
    valhalla_export_edges valhalla_expand_bounding_box valhalla_service)

## Valhalla data tools
set(valhalla_data_tools valhalla_build_statistics valhalla_ways_to_edges valhalla_validate_transit
  valhalla_benchmark_admins valhalla_build_connectivity	valhalla_build_tiles valhalla_build_admins
  valhalla_convert_transit valhalla_ingest_transit valhalla_query_transit valhalla_add_predicted_traffic
  valhalla_assign_speeds valhalla_add_elevation valhalla_build_landmarks valhalla_add_landmarks
  valhalla_add_custom_attributes)

## Valhalla services
set(valhalla_services valhalla_loki_worker valhalla_odin_worker valhalla_thor_worker)

if(ENABLE_TOOLS)
  foreach(program ${valhalla_programs})
    get_source_path(path ${program})
    add_executable(${program} ${path})
    set_target_properties(${program} PROPERTIES FOLDER "Tools")
    create_source_groups("Source Files" ${path})
    target_link_libraries(${program} valhalla $<$<BOOL:${ENABLE_COVERAGE}>:gcov>)
    target_include_directories(${program} PRIVATE ${cxxopts_include_dir})
    install(TARGETS ${program} DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT runtime)
  endforeach()
endif()

if(ENABLE_DATA_TOOLS)
  foreach(program ${valhalla_data_tools})
    get_source_path(path ${program})
    add_executable(${program} ${path})
    create_source_groups("Source Files" ${path})
    set_target_properties(${program} PROPERTIES FOLDER "Data Tools")
    target_include_directories(${program} PRIVATE ${cxxopts_include_dir})
    target_link_libraries(${program} valhalla $<$<BOOL:${ENABLE_COVERAGE}>:gcov>)
    if (LuaJIT_FOUND AND APPLE AND CMAKE_HOST_SYSTEM_PROCESSOR STREQUAL "x86_64")
      # Using LuaJIT on macOS on Intel processors requires a couple of extra linker flags
      target_link_options(${program} PUBLIC -pagezero_size 10000 -image_base 100000000)
    endif()
    install(TARGETS ${program} DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT runtime)
  endforeach()

  # Target-specific dependencies
  target_sources(valhalla_build_statistics
    PUBLIC
      ${VALHALLA_SOURCE_DIR}/src/mjolnir/statistics.cc
      ${VALHALLA_SOURCE_DIR}/src/mjolnir/statistics_database.cc)
endif()

if(ENABLE_SERVICES)
  foreach(program ${valhalla_services})
    add_executable(${program} src/${program}.cc)
    create_source_groups("Source Files" src/${program}.cc)
    set_target_properties(${program} PROPERTIES FOLDER "Services")
    target_link_libraries(${program} valhalla $<$<BOOL:${ENABLE_COVERAGE}>:gcov>)
    install(TARGETS ${program} DESTINATION "${CMAKE_INSTALL_BINDIR}" COMPONENT runtime)
  endforeach()
endif()

## Python bindings
# needs to be after defining the tool targets above
if(ENABLE_PYTHON_BINDINGS)
  set(Python_FIND_STRATEGY LOCATION)
  set(Python_FIND_REGISTRY NEVER)
  set(Python_FIND_IMPLEMENTATIONS CPython)
  set(Python_FIND_VIRTUALENV ONLY)
  find_package(Python COMPONENTS Interpreter Development Development.Module Development.SABIModule)
  add_subdirectory(src/bindings/python)
  if (NOT Python_FOUND)
    set(ENABLE_PYTHON_BINDINGS OFF)
    message(WARNING "Python development version not found, skipping Python bindings...")
  endif()
endif()

# add the scripts to the build folder as well
foreach(script valhalla_build_config valhalla_build_elevation
  valhalla_build_extract valhalla_build_timezones valhalla_build_custom_attributes_extract)
  configure_file(${VALHALLA_SOURCE_DIR}/scripts/${script} ${CMAKE_BINARY_DIR}/${script} COPYONLY)

  install(
    FILES
      scripts/${script}
    DESTINATION "${CMAKE_INSTALL_BINDIR}"
    PERMISSIONS
      OWNER_READ OWNER_WRITE OWNER_EXECUTE
      GROUP_READ GROUP_EXECUTE
      WORLD_READ WORLD_EXECUTE
      COMPONENT runtime
    )
endforeach()

install(FILES COPYING CHANGELOG.md
  DESTINATION "${CMAKE_INSTALL_DOCDIR}"
  COMPONENT runtime)

# install third_party
install(DIRECTORY ${rapidjson_include_dir}/rapidjson
  DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/valhalla/third_party")
install(DIRECTORY ${date_include_dir}/date
  DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/valhalla/third_party")
if (WIN32)
  install(FILES ${dirent_include_dir}/dirent.h
    DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}/valhalla/third_party")
endif()

if(ENABLE_TESTS OR INSTALL_TEST_LIB)
  add_subdirectory(test)
endif()

## Coverage report targets
if(ENABLE_COVERAGE)
  find_program(GENHTML_PATH NAMES genhtml genhtml.perl genhtml.bat)
  if(NOT GENHTML_PATH)
    message(FATAL_ERROR "no genhtml installed")
  endif()

  set(FASTCOV_PATH ${VALHALLA_SOURCE_DIR}/third_party/fastcov/fastcov.py)
  add_custom_command(OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/coverage.info
    COMMAND ${FASTCOV_PATH} -d . --exclude /usr/ third_party/ ${CMAKE_CURRENT_BINARY_DIR}/ --lcov -o coverage.info
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    DEPENDS check)

  add_custom_target(coverage
    COMMAND ${GENHTML_PATH} --prefix ${CMAKE_CURRENT_BINARY_DIR} --output-directory coverage --title "Test Coverage" --legend --show-details coverage.info --ignore-errors=negative
    WORKING_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}
    DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/coverage.info)
  set_target_properties(coverage PROPERTIES FOLDER "Tests")
endif()

## Packaging via CPack
include(CPackComponent)

string(TOLOWER "${CMAKE_PROJECT_NAME}" CPACK_PACKAGE_NAME)
set(CPACK_PACKAGE_VERSION_MAJOR ${VALHALLA_VERSION_MAJOR})
set(CPACK_PACKAGE_VERSION_MINOR ${VALHALLA_VERSION_MINOR})
set(CPACK_PACKAGE_VERSION_PATCH ${VALHALLA_VERSION_PATCH})
set(CPACK_PACKAGE_VERSION "${CPACK_PACKAGE_VERSION_MAJOR}.${CPACK_PACKAGE_VERSION_MINOR}.${CPACK_PACKAGE_VERSION_PATCH}${CPACK_PACKAGE_VERSION_SUFFIX}")
set(CPACK_PACKAGE_CONTACT "Team Valhalla <valhalla@mapzen.com>")
set(CPACK_RESOURCE_FILE_LICENSE "${VALHALLA_SOURCE_DIR}/LICENSE.md")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY "OpenStreetMap Routing API
 A set of routing APIs designed around OSM map data using
 dynamic costing and a tiled data structure")
  set(CPACK_COMPONENT_PYTHON_DESCRIPTION "OpenStreetMap Routing Python Bindings
 A set routing APIs designed around OSM map data using
 dynamic costing and a tiled data structure and
 accompanying tools and services used to analyse and
 compute routes using those APIs")
set(CPACK_STRIP_FILES TRUE)
set(CPACK_SOURCE_PACKAGE_FILE_NAME "libvalhalla")

if(${CPACK_GENERATOR} MATCHES "^DEB$")
  set(CPACK_DEBIAN_PACKAGE_HOMEPAGE "https://github.com/valhalla/")
  set(CPACK_DEBIAN_FILE_NAME "DEB-DEFAULT")
  set(CPACK_DEBIAN_PACKAGE_SHLIBDEPS ON)

  set(CPACK_DEBIAN_SHARED_PACKAGE_NAME "libvalhalla0")
  set(CPACK_DEBIAN_SHARED_PACKAGE_SECTION "contrib/libs")

  set(CPACK_DEBIAN_DEVELOPMENT_PACKAGE_NAME "libvalhalla-dev")
  set(CPACK_DEBIAN_DEVELOPMENT_PACKAGE_DEPENDS "libvalhalla0 (= ${CPACK_PACKAGE_VERSION})")

  set(CPACK_DEBIAN_RUNTIME_PACKAGE_NAME "valhalla-bin")
  set(CPACK_DEBIAN_RUNTIME_PACKAGE_SECTION "contrib/misc")
  set(CPACK_DEBIAN_RUNTIME_PACKAGE_DEPENDS "libvalhalla0 (= ${CPACK_PACKAGE_VERSION})")

  set(CPACK_DEBIAN_PYTHON_PACKAGE_NAME "python-valhalla")
  set(CPACK_DEBIAN_PYTHON_PACKAGE_SECTION "python")
  set(CPACK_DEBIAN_PYTHON_PACKAGE_DEPENDS "libvalhalla0 (= ${CPACK_PACKAGE_VERSION})")

  if("${CMAKE_CXX_LIBRARY_ARCHITECTURE}" MATCHES "arm-linux-gnueabihf")
    set(CPACK_DEBIAN_PACKAGE_ARCHITECTURE armhf)
  endif()

  message(STATUS "Configured deb packages of ${CMAKE_CXX_LIBRARY_ARCHITECTURE} build for ${CPACK_DEBIAN_PACKAGE_ARCHITECTURE}")
endif()

if(BUILD_SHARED_LIBS)
  set(CPACK_COMPONENTS_ALL "shared;runtime;python")
else()
  set(CPACK_COMPONENTS_ALL "development")
endif()

set(CPACK_PROJECT_CONFIG_FILE ${VALHALLA_SOURCE_DIR}/cmake/CPackConfig.cmake)
set(CPACK_DEBIAN_PACKAGE_DEBUG OFF)
include(CPack)

configure_file(cmake/uninstall.cmake.in ${CMAKE_CURRENT_BINARY_DIR}/valhalla_uninstall.cmake @ONLY)
add_custom_target(uninstall COMMAND ${CMAKE_COMMAND} -P ${CMAKE_CURRENT_BINARY_DIR}/valhalla_uninstall.cmake)
