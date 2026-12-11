# -*- coding: utf-8 -*-

import os
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import valhalla

try:
    from valhalla import __main__ as cli_main
    from valhalla import _scripts
except ImportError:
    # non-SKBUILD CMake builds don't copy _scripts.py/__main__.py to the build dir
    valhalla.__path__.append(str(Path(__file__).resolve().parents[3] / "src/bindings/python/valhalla"))
    from valhalla import __main__ as cli_main
    from valhalla import _scripts


class TestCliScripts(unittest.TestCase):
    def setUp(self):
        self._td = tempfile.TemporaryDirectory()
        self.addCleanup(self._td.cleanup)
        self.bin_dir = Path(self._td.name).resolve()

        for target in (_scripts, cli_main):
            p = patch.object(target, "PYVALHALLA_BIN_DIR", self.bin_dir)
            p.start()
            self.addCleanup(p.stop)

        run_patcher = patch("subprocess.run")
        self.run_mock = run_patcher.start()
        self.addCleanup(run_patcher.stop)

    def _touch(self, name):
        path = self.bin_dir / name
        path.write_bytes(b"")
        return path

    @patch.object(_scripts, "IS_WIN", False)
    def test_quiet_flag(self):
        exe = self._touch("valhalla_build_tiles")

        with patch("sys.argv", ["__main__.py", "--quiet", "valhalla_build_tiles", "-c", "cfg.json"]):
            _scripts.run(from_main=True)
        self.assertEqual(self.run_mock.call_args[0][0], [str(exe), "-c", "cfg.json"])
        self.assertEqual(self.run_mock.call_args[1]["stdout"], subprocess.DEVNULL)

        with patch("sys.argv", ["__main__.py", "valhalla_build_tiles", "-q", "--quiet", "-h"]):
            _scripts.run(from_main=True)
        self.assertEqual(self.run_mock.call_args[0][0], [str(exe), "-h"])

    @patch.object(_scripts, "IS_WIN", False)
    @patch.dict(os.environ, {"PATH": ""})
    def test_unactivated_venv(self):
        exe = self._touch("valhalla_build_tiles")

        with patch("sys.argv", ["/venv/bin/valhalla_build_tiles", "-h"]):
            _scripts.run(from_main=False)
        self.assertEqual(self.run_mock.call_args[0][0], [str(exe), "-h"])
        self.assertNotEqual(self.run_mock.call_args[1]["stdout"], subprocess.DEVNULL)

    @patch.object(_scripts, "IS_WIN", True)
    def test_windows_exe_suffix(self):
        exe = self._touch("valhalla_build_tiles.exe")

        with patch("sys.argv", ["C:/venv/Scripts/valhalla_build_tiles", "-h"]):
            _scripts.run(from_main=False)
        self.assertEqual(self.run_mock.call_args[0][0], [str(exe), "-h"])

        for prog in ("valhalla_build_tiles", "valhalla_build_tiles.exe"):
            with patch("sys.argv", ["__main__.py", prog, "-h"]):
                _scripts.run(from_main=True)
            self.assertEqual(self.run_mock.call_args[0][0], [str(exe), "-h"])

    @patch.object(_scripts, "IS_WIN", False)
    def test_invalid_invocation(self):
        self._touch("valhalla_build_tiles")

        with patch("sys.argv", ["__main__.py", "--quiet"]):
            with self.assertRaises(ValueError):
                _scripts.run(from_main=True)
            with self.assertRaises(SystemExit) as cm:
                cli_main.main()
            self.assertEqual(cm.exception.code, 1)

        with patch("sys.argv", ["__main__.py", "nonexistent"]):
            with self.assertRaises(FileNotFoundError):
                _scripts.run(from_main=True)


if __name__ == "__main__":
    unittest.main()
