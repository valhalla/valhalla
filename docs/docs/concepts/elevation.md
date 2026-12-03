# Elevation Lookup Service

This document describes how to run an elevation lookup service using Valhalla. Documentation for querying this service can be found [here](../api/elevation.md).

## Running

The easiest way to start an elevation service is to run valhalla via Docker, download elevation data, and start the service. Or you can build Valhalla from source. See the main [README](https://github.com/valhalla/valhalla/blob/master/README.md) for installation instructions.

The following bash should be enough to make some get some elevation data and start a server using it:

```bash
# Be sure that the parallel and curl dependencies are installed
sudo apt-get install parallel
sudo apt-get install curl
# grab data for the whole world (it's about 1.6TB) or a smaller bounding box
valhalla_build_elevation -180 180 -90 90 ./elevation_tiles $(nproc)
#configure the server
valhalla_build_config --additional-data-elevation ./elevation_tiles > config.json
#start up the server with the config and number of threads
valhalla_service config.json 1
#curl it directly if you like:
curl http://localhost:8002/height --data '{"range":true,"shape":[{"lat":40.712431,"lon":-76.504916},{"lat":40.712275,"lon":-76.605259},{"lat":40.712122,"lon":-76.805694},{"lat":40.722431,"lon":-76.884916},{"lat":40.812275,"lon":-76.905259},{"lat":40.912122,"lon":-76.965694}]' | jq '.'

#HAVE FUN!
```

## PMTiles elevation (Mapterhorn)

`additional_data.elevation` can point to a `.pmtiles` archive of 512x512 Terrarium WebP tiles, such as [Mapterhorn](https://mapterhorn.com). Valhalla needs `ENABLE_WEBP`, which is on when CMake finds `libwebp`; without it the tile build fails with `PMTiles elevation needs Valhalla built with WebP support`. `valhalla_build_tiles` writes elevation into the graph tiles, so a new elevation source needs a rebuild.

Mapterhorn data is at `https://download.mapterhorn.com/`, listed in [`download_urls.json`](https://download.mapterhorn.com/download_urls.json). The commands below need the [`pmtiles` CLI](https://docs.protomaps.com/pmtiles/cli), and the z13 one also `curl` and `jq`.

### Whole world at z12

`planet.pmtiles` covers the world at zooms 0-12 (356 GB), about 13 m per pixel in central Europe. `pmtiles extract` reads it remotely and downloads only your area:

```bash
B=5.57,45.67,10.74,48.12    # min_lon,min_lat,max_lon,max_lat of your OSM extract, here Switzerland
pmtiles extract planet.pmtiles region.pmtiles --bucket=https://download.mapterhorn.com --bbox=$B --minzoom=12 --maxzoom=12
valhalla_build_config --additional-data-elevation $PWD/region.pmtiles > config.json
```

`osmium fileinfo -e -g data.bbox your.osm.pbf | tr -d '()'` prints the bbox of an OSM extract. Add `--dry-run` to see the download size first. With an existing config, set `additional_data.elevation` to the file's path instead.

Tile builds can also read `planet.pmtiles` remotely, with no download. Elevation tiles are fetched with HTTP range requests, so set `mjolnir.max_concurrent_reader_users` (default 1) to the number of build threads. For a planet-wide tile build, download `planet.pmtiles` first.

```bash
valhalla_build_config --additional-data-elevation-url https://download.mapterhorn.com/planet.pmtiles \
  --mjolnir-max-concurrent-reader-users 8 > config.json    # your build thread count
```

### Higher resolution where available (z13)

Where Mapterhorn has a high-resolution source such as LiDAR, it publishes zoom 13 and up in regional archives `6-{x}-{y}.pmtiles`. Merge z12 of the planet with the regional archives covering your area into one file. `Z` is the max zoom, see [Choosing a max zoom](#choosing-a-max-zoom).

```bash
B=5.57,45.67,10.74,48.12    # min_lon,min_lat,max_lon,max_lat of your OSM extract, here Switzerland
Z=13
U=https://download.mapterhorn.com
# regional archives that intersect the bbox
files=($(curl -s $U/download_urls.json | jq -r --arg b "$B" '
  ($b | split(",") | map(tonumber)) as [$x0, $y0, $x1, $y1]
  | .items[] | select(.min_zoom >= 13 and .min_lon < $x1 and .max_lon > $x0
                      and .min_lat < $y1 and .max_lat > $y0) | .name'))
pmtiles extract planet.pmtiles z12.pmtiles --bucket=$U --bbox=$B --minzoom=12 --maxzoom=12
for f in "${files[@]}"; do
  pmtiles extract $f ${f%.pmtiles}-z$Z.pmtiles --bucket=$U --bbox=$B --maxzoom=$Z
done
pmtiles merge z12.pmtiles $(for f in "${files[@]}"; do echo ${f%.pmtiles}-z$Z.pmtiles; done) region.pmtiles
valhalla_build_config --additional-data-elevation $PWD/region.pmtiles > config.json
```

If `files` is empty, Mapterhorn has no high-resolution data for your area and z12 is all there is. Valhalla uses the highest zoom available at each point, so outside the regional archives the merged file falls back to z12.

### Choosing a max zoom

z12 can use Mapterhorn's `planet.pmtiles` directly. Higher zooms need the merge recipe above: they give more precise elevation, but the download is bigger and the elevation build takes longer. The graph tiles stay the same size. Regional archives go up to z18 where the source data allows.

The table below comes from Switzerland, where the terrain is steep enough for elevation to matter, measured on 1340 km of sample routes against Mapterhorn's z17 LiDAR data.

| Max zoom | Pixel size at 47°N | Download (Switzerland) | Elevation error | Slope error | Elevation build time |
|----------|--------------------|------------------------|-----------------|-------------|----------------------|
| 12       | 13 m               | 0.3 GB                 | 0.38 m          | 0.40%       | 1x                   |
| 13       | 6.5 m              | 1.5 GB                 | 0.21 m          | 0.20%       | 1.1x                 |
| 14       | 3.3 m              | 3.5 GB                 | 0.17 m          | 0.14%       | 3.1x                 |
| 15       | 1.6 m              | 11 GB                  | 0.16 m          | 0.14%       | 7.8x                 |

Elevation error is the mean difference from the LiDAR data every 30 m along the routes, and slope error is the same over 90 m stretches. Build times are relative to z12. For comparison, the `valhalla_build_elevation` tiles (about 30 m per pixel) are off by 4.0 m and 3.0%.

z13 halves the error of z12. Higher zooms add little on most roads, because Valhalla stores road elevation at most every 32 m. Roads next to steep terrain are the exception: on [a road between the Walensee and a cliff](https://www.openstreetmap.org/way/80574280), z14 cuts the z13 error by more than half.

## See Also

- [API docs](../api/elevation.md) for `/height` endpoint
- [Skadi module](../contributing/architecture/skadi.md) for working with digital elevation model (DEM) data
- [Terrain tiles](https://registry.opendata.aws/terrain-tiles/) for download from Amazon Web Services Public Datasets program
- [Mapterhorn](https://mapterhorn.com) terrain tiles and their [sources and attribution](https://mapterhorn.com/attribution)
