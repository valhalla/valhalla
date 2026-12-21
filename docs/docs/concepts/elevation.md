# Elevation

Valhalla uses elevation in two ways. `valhalla_build_tiles` samples it along every edge and stores it in the graph tiles (a new source needs a rebuild), where it feeds [elevation costing](costing/elevation-costing.md) and the `elevation_interval` output of the route and map matching APIs. The `/height` endpoint ([API docs](../api/elevation.md)) looks it up per request.

There are two sources of elevation data:

- [HGT tiles](#hgt-tiles) from the [AWS terrain tiles](https://registry.opendata.aws/terrain-tiles/), about 30 m per pixel.
- [Mapterhorn PMTiles](#mapterhorn-pmtiles), 13 m per pixel in central Europe and much finer where Mapterhorn has high-resolution sources such as LiDAR.

`additional_data.elevation` points to local data, either a directory of HGT tiles or a `.pmtiles` file. Tile builds can read remote data instead through `additional_data.elevation_url`, while `/height` only reads local data.

## Running an elevation lookup service

The easiest way to start an elevation service is to run valhalla via Docker, download elevation data, and start the service. Or you can build Valhalla from source. See the main [README](https://github.com/valhalla/valhalla/blob/master/README.md) for installation instructions.

The following bash should be enough to get some elevation data and start a server using it:

```bash
# grab data for the whole world (it's about 1.6TB uncompressed) or a smaller bounding box
valhalla_build_elevation --from-bbox -77,40,-76,41 -o ./elevation_tiles -p $(nproc)
#configure the server
valhalla_build_config --additional-data-elevation ./elevation_tiles > config.json
#start up the server with the config and number of threads
valhalla_service config.json 1
#curl it directly if you like:
curl http://localhost:8002/height --data '{"range":true,"shape":[{"lat":40.712431,"lon":-76.504916},{"lat":40.712275,"lon":-76.605259},{"lat":40.712122,"lon":-76.805694},{"lat":40.722431,"lon":-76.884916},{"lat":40.812275,"lon":-76.905259},{"lat":40.912122,"lon":-76.965694}]}' | jq '.'

#HAVE FUN!
```

## HGT tiles

For a tile build, download the HGT tiles covering your OSM extract. `osmium fileinfo -e -g data.bbox your.osm.pbf | tr -d '()'` prints its bbox; the examples on this page use Switzerland. With an existing config, set the keys the examples pass to `valhalla_build_config` instead.

```bash
valhalla_build_elevation --from-bbox 5.57,45.67,10.74,48.12 -o $PWD/elevation_tiles -p $(nproc)
valhalla_build_config --additional-data-elevation $PWD/elevation_tiles > config.json
```

Or build the graph in two steps, so that `valhalla_build_elevation` downloads only the HGT tiles the graph covers:

```bash
valhalla_build_tiles -c config.json -e build your.osm.pbf    # the graph, without elevation
valhalla_build_elevation --from-tiles -c config.json -p $(nproc)
valhalla_build_tiles -c config.json -s enhance               # the rest, with elevation
```

Tile builds can also fetch the tiles from a server: set `additional_data.elevation_url` to a URL containing `{tilePath}` on a server with uncompressed HGT files, and the fetched tiles are stored in `additional_data.elevation`.

## Mapterhorn PMTiles

`additional_data.elevation` can point to a `.pmtiles` archive of 512x512 Terrarium WebP tiles, such as [Mapterhorn](https://mapterhorn.com). Valhalla needs `ENABLE_WEBP`, which is on when CMake finds `libwebp`. The commands below need the [`pmtiles` CLI](https://docs.protomaps.com/pmtiles/cli), and the merge script below also `curl` and `jq`.

Mapterhorn data is at `https://download.mapterhorn.com/`, listed in [`download_urls.json`](https://download.mapterhorn.com/download_urls.json):

- `planet.pmtiles` covers the world at z0-z12 (356 GB).
- `6-{x}-{y}.pmtiles` regional archives have z13 and up, to z18 where the source data allows. The [coverage map](https://mapterhorn.com/coverage) shows where they exist.

Valhalla samples each point at the highest zoom the archive has there, up to `additional_data.elevation_max_zoom` (13 by default, see [Choosing a max zoom](#choosing-a-max-zoom)).

Tile builds can also read an archive remotely through `additional_data.elevation_url`. Elevation tiles are fetched with HTTP range requests, so set `mjolnir.max_concurrent_reader_users` (default 1) to the number of build threads. A local archive is better for anything but a one-off regional build: remote tiles are only cached in memory (`additional_data.elevation_cache_size`, 1 GiB by default), so a build fetches them again after they are evicted, and every build starts over.

### Planet archive (z12)

`pmtiles extract` reads `planet.pmtiles` remotely and downloads only your area. Add `--dry-run` to see the download size first.

```bash
pmtiles extract planet.pmtiles region.pmtiles --bucket=https://download.mapterhorn.com --bbox=5.57,45.67,10.74,48.12 --minzoom=12 --maxzoom=12
valhalla_build_config --additional-data-elevation $PWD/region.pmtiles > config.json
```

Or read the planet remotely in the tile build:

```bash
valhalla_build_config --additional-data-elevation-url https://download.mapterhorn.com/planet.pmtiles \
  --mjolnir-max-concurrent-reader-users 8 > config.json    # your build thread count
```

### Higher resolution where available

When your extract lies within one regional archive, the tile build can read it directly. Switzerland lies within `6-33-22.pmtiles`:

```bash
valhalla_build_config --additional-data-elevation-url https://download.mapterhorn.com/6-33-22.pmtiles \
  --mjolnir-max-concurrent-reader-users 8 > config.json
```

That archive goes up to z18, and `elevation_max_zoom` keeps the build at z13 unless you raise it. Roads outside the archive get no elevation.

To fall back to z12 outside the regional archives, or to work from a local file, merge z12 of the planet with the regional archives covering your area into one file. `Z` is the max zoom:

```bash
B=5.57,45.67,10.74,48.12    # min_lon,min_lat,max_lon,max_lat of your OSM extract, here Switzerland
Z=13
U=https://download.mapterhorn.com
# regional archives that intersect the bbox
files=($(curl -s $U/download_urls.json | jq -r --arg b "$B" '
  ($b | split(",") | map(tonumber)) as [$x0, $y0, $x1, $y1]
  | .items[] | select(.min_zoom >= 13 and .min_lon < $x1 and .max_lon > $x0
                      and .min_lat < $y1 and .max_lat > $y0) | .name'))
# --region=your.geojson instead of --bbox=$B downloads only your extract's area
pmtiles extract planet.pmtiles z12.pmtiles --bucket=$U --bbox=$B --minzoom=12 --maxzoom=12
for f in "${files[@]}"; do
  pmtiles extract $f ${f%.pmtiles}-z$Z.pmtiles --bucket=$U --bbox=$B --maxzoom=$Z
done
pmtiles merge z12.pmtiles $(for f in "${files[@]}"; do echo ${f%.pmtiles}-z$Z.pmtiles; done) region.pmtiles
valhalla_build_config --additional-data-elevation $PWD/region.pmtiles \
  --additional-data-elevation-max-zoom $Z > config.json
```

If `files` is empty, Mapterhorn has no high-resolution data for your area and z12 is all there is.

For the whole world, set `B=-180,-90,180,90`. The merged archive at z13 is about 424 GB.

### Choosing a max zoom

Higher zooms give more precise elevation, but the elevation build takes longer and reads more data. The graph tiles stay the same size.

The table below comes from Switzerland, where the terrain is steep enough for elevation to matter. z12 was built from `planet.pmtiles` and z13 to z15 from `6-33-22.pmtiles` with each `elevation_max_zoom`, then measured on 1340 km of sample routes against Mapterhorn's z17 LiDAR data.

| `elevation_max_zoom` | Pixel size at 47°N | Download (Switzerland) | Elevation error | Slope error | Elevation build time |
|----------------------|--------------------|------------------------|-----------------|-------------|----------------------|
| 12                   | 13 m               | 0.13 GB                | 0.38 m          | 0.40%       | 1x                   |
| 13 (default)         | 6.5 m              | 0.64 GB                | 0.21 m          | 0.20%       | 1.1x                 |
| 14                   | 3.3 m              | 2.6 GB                 | 0.17 m          | 0.14%       | 3.1x                 |
| 15                   | 1.6 m              | 10 GB                  | 0.16 m          | 0.14%       | 7.8x                 |

Elevation error is the mean difference from the LiDAR data at points 30 m apart along the routes, and slope error is the same over 90 m stretches. Build times are relative to z12 with the default 1 GiB `additional_data.elevation_cache_size`; raise it for higher zooms, which need four times as many tiles per level. For comparison, the HGT tiles are off by 4.0 m and 3.0%.

Higher zooms add little on most roads, because Valhalla stores road elevation at most every 32 m. Roads next to steep terrain are the exception: on [a road between the Walensee and a cliff](https://www.openstreetmap.org/way/80574280), z14 cuts the z13 error by more than half.

## See also

- [API docs](../api/elevation.md) for `/height` endpoint
- [Elevation costing](costing/elevation-costing.md) for how grades and slopes affect routes
- [Skadi module](../contributing/architecture/skadi.md) for working with digital elevation model (DEM) data
- [Mapterhorn](https://mapterhorn.com) terrain tiles and their [sources and attribution](https://mapterhorn.com/attribution)
