"""Deprecated shim. The ``valhalla_build_extract`` Python script was replaced by the C++
executable of the same name, the tar extract helpers live in ``valhalla.baldr.utils``
(``build_tile_extract``, ``build_traffic_extract``, ``tar_index``).

Will be removed in a future release.
"""

import tarfile
import time
import warnings

from .baldr import GraphId
from .baldr.utils.tar_index import INDEX_BIN_FORMAT, INDEX_BIN_SIZE, INDEX_FILE

warnings.warn(
    "`valhalla.valhalla_build_extract` is deprecated and will be removed in a future release, "
    "use `valhalla.baldr.utils` instead",
    DeprecationWarning,
    stacklevel=2,
)


def get_tile_id(path: str) -> int:
    """Turns a tile path into a numeric GraphId, including the level"""
    return GraphId.from_tile_path(str(path).replace("\\", "/")).value


def get_tar_info(name: str, size: int) -> tarfile.TarInfo:
    """Creates and returns a tarinfo object"""
    tarinfo = tarfile.TarInfo(name)
    tarinfo.size = size
    tarinfo.mtime = int(time.time())
    tarinfo.type = tarfile.REGTYPE
    return tarinfo


__all__ = ["INDEX_BIN_FORMAT", "INDEX_BIN_SIZE", "INDEX_FILE", "get_tar_info", "get_tile_id"]
