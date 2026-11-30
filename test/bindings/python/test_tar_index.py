# -*- coding: utf-8 -*-

import io
import struct
import tarfile
import tempfile
import unittest
from pathlib import Path

from valhalla.baldr import GraphId, GraphTileHeader
from valhalla.baldr.utils import (
    INDEX_FILE,
    build_tile_extract,
    build_traffic_extract,
    decode_tar_index,
    get_tile_base_lon_lat,
    get_tile_ids_from_bbox,
    list_tiles,
    write_tar_index,
)
from valhalla.baldr.utils.tar_index import INDEX_BIN_SIZE

TILES = ("0/003/015.gph", "1/047/701.gph", "2/000/820/135.gph")


def synth_tile(tile_checksum: int, payload_len: int) -> bytes:
    h = GraphTileHeader()
    h.tile_checksum = tile_checksum
    return h.to_bytes() + b"\x00" * payload_len


def build_extract(tar_path: Path, tiles: dict, index_entries: int | None = None) -> None:
    """A tile tar the way valhalla_build_extract lays it out: an index.bin
    placeholder as the first member, then the tiles."""
    with tarfile.open(tar_path, "w") as tar:
        placeholder = tarfile.TarInfo(INDEX_FILE)
        placeholder.size = (len(tiles) if index_entries is None else index_entries) * INDEX_BIN_SIZE
        tar.addfile(placeholder, io.BytesIO(b"\x00" * placeholder.size))
        for rel, data in tiles.items():
            info = tarfile.TarInfo(rel)
            info.size = len(data)
            tar.addfile(info, io.BytesIO(data))


class TestTarIndex(unittest.TestCase):
    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.addCleanup(self._td.cleanup)
        self.tar_path = Path(self._td.name) / "tiles.tar"
        self.tiles = {rel: synth_tile(i + 1, 100 * (i + 1)) for i, rel in enumerate(TILES)}

    def test_write_then_read_roundtrip(self):
        build_extract(self.tar_path, self.tiles)

        written = write_tar_index(self.tar_path)

        self.assertEqual(decode_tar_index(self.tar_path), written)
        self.assertEqual(
            [entry.tile_id for entry in written], [GraphId.from_tile_path(rel) for rel in TILES]
        )
        self.assertEqual([entry.size for entry in written], [len(self.tiles[rel]) for rel in TILES])
        # offsets point at each tile's data: reading there yields the tile bytes
        with open(self.tar_path, "rb") as tar_file:
            for entry, rel in zip(written, TILES):
                tar_file.seek(entry.offset)
                self.assertEqual(tar_file.read(entry.size), self.tiles[rel])

    def test_reads_raw_bytes(self):
        build_extract(self.tar_path, self.tiles)
        entries = write_tar_index(self.tar_path)

        # the remote-consumer path: the index fetched as raw bytes (e.g. an
        # HTTP range request), decoded without touching the tar
        with tarfile.open(self.tar_path, "r") as tar:
            raw = tar.extractfile(INDEX_FILE).read()
        self.assertEqual(decode_tar_index(raw), entries)

        with self.assertRaises(ValueError):
            decode_tar_index(raw[:-1])

    def test_rejects_tar_without_leading_index(self):
        with tarfile.open(self.tar_path, "w") as tar:
            rel, data = next(iter(self.tiles.items()))
            info = tarfile.TarInfo(rel)
            info.size = len(data)
            tar.addfile(info, io.BytesIO(data))

        with self.assertRaises(ValueError):
            decode_tar_index(self.tar_path)
        with self.assertRaises(ValueError):
            write_tar_index(self.tar_path)

    def test_rejects_wrong_size_placeholder(self):
        build_extract(self.tar_path, self.tiles, index_entries=len(self.tiles) - 1)
        with self.assertRaises(ValueError):
            write_tar_index(self.tar_path)


class TestTileExtract(unittest.TestCase):
    TILES = TILES

    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.addCleanup(self._td.cleanup)
        self.root = Path(self._td.name)
        self.tile_dir = self.root / "tiles"
        self.tiles = {}
        for i, rel in enumerate(self.TILES):
            self.tiles[rel] = synth_tile(i + 1, 100)
            (self.tile_dir / rel).parent.mkdir(parents=True, exist_ok=True)
            (self.tile_dir / rel).write_bytes(self.tiles[rel])

    def test_list_tiles(self):
        self.assertEqual(list_tiles(str(self.tile_dir)), [GraphId.from_tile_path(r) for r in self.TILES])

    def test_build_tile_extract(self):
        out = self.root / "out" / "tiles.tar"
        self.assertEqual(build_tile_extract(str(self.tile_dir), str(out)), len(self.TILES))

        entries = decode_tar_index(out)
        self.assertEqual([e.tile_id for e in entries], [GraphId.from_tile_path(r) for r in self.TILES])
        with open(out, "rb") as f:
            for entry, rel in zip(entries, self.TILES):
                f.seek(entry.offset)
                self.assertEqual(f.read(entry.size), self.tiles[rel])
        with tarfile.open(out) as tar:
            self.assertEqual(tar.getnames(), [INDEX_FILE, *self.TILES])

        # tile ids from the helpers can be passed as is, tiles not in the source are skipped
        subset = self.root / "subset.tar"
        lon, lat = get_tile_base_lon_lat(GraphId.from_tile_path(self.TILES[2]))
        level_2 = get_tile_ids_from_bbox(lon - 1, lat - 1, lon + 1, lat + 1, [2])
        self.assertEqual(build_tile_extract(str(out), str(subset), level_2), 1)

        with self.assertRaises(RuntimeError):
            build_tile_extract(str(self.tile_dir), str(self.root / "none.tar"), [GraphId(0, 2, 0)])

    def test_build_traffic_extract(self):
        out = self.root / "traffic.tar"
        self.assertEqual(build_traffic_extract(str(self.tile_dir), str(out)), len(self.TILES))
        with open(out, "rb") as f:
            for entry in decode_tar_index(out):
                f.seek(entry.offset)
                # header-only tiles have no edges, so a traffic tile is just its header
                self.assertEqual(entry.size, 32)
                tile_id, last_update, edge_count = struct.unpack("<QQI", f.read(20))
                self.assertEqual((tile_id, last_update, edge_count), (entry.tile_id.value, 0, 0))


if __name__ == "__main__":
    unittest.main()
