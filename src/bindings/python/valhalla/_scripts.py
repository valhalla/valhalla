import os
from pathlib import Path
import platform
import subprocess
import sys

from . import PYVALHALLA_DIR


PYVALHALLA_BIN_DIR = PYVALHALLA_DIR.joinpath("bin").resolve()
IS_WIN = platform.system().lower() == "windows"

WIN_LIB_DIR = (
    str(Path(__file__).parent.parent.joinpath("pyvalhalla.libs").resolve())
    + os.pathsep
    + os.environ.get("PATH", "")
)


def run(from_main=False) -> None:
    """
    Parses the command line arguments and runs the Valhalla executables with the
    provided arguments. Note, by default we assume this is not being called by
    __main__.py via e.g. 'python -m valhalla ...', but directly with e.g.
    'valhalla_build_tiles -h'. sys.argv relates to different executables for
    both scenarios.

    :param from_main: We parse sys.argv differently if it's called from __main__.py
    """
    # --quiet/-q is our option, don't pass it to the executables
    args = []
    is_quiet = False
    for arg in sys.argv[1:]:
        if arg in ("--quiet", "-q"):
            is_quiet = True
        else:
            args.append(arg)

    if from_main:
        if not args:
            raise ValueError("No executable specified")
        prog, prog_args = args[0], args[1:]
    else:
        prog, prog_args = Path(sys.argv[0]).name, args

    # pip on Windows omits .exe from sys.argv[0], while 'python -m valhalla' may include it
    if IS_WIN and not prog.lower().endswith(".exe"):
        prog += ".exe"

    prog_path = PYVALHALLA_BIN_DIR.joinpath(prog).resolve()
    if not prog_path.is_file():
        raise FileNotFoundError(f"Can't find executable at {prog_path}")

    print(f"[INFO] Running {prog_path} with args: {prog_args}...")

    # recommended way to call exe
    proc = subprocess.run(
        [str(prog_path)] + prog_args,
        stderr=sys.stderr,
        stdout=subprocess.DEVNULL if is_quiet else sys.stdout,
        # on Win we need to add the path to vendored DLLs manually, see
        # https://github.com/adang1345/delvewheel/issues/62#issuecomment-2977988121
        env=(dict(os.environ, PATH=WIN_LIB_DIR) if IS_WIN else None),
    )

    # raises CalledProcessError if not successful
    proc.check_returncode()
