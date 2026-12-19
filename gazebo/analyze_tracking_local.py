"""Run the preserved tracking audit using a temporary Linux-local ULog copy."""
import runpy
import shutil
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

import pyulog


if __name__ == "__main__":
    run = Path(sys.argv[1])
    original = pyulog.ULog
    with TemporaryDirectory(prefix="inspection-tracking-log-") as scratch:
        local = Path(scratch) / "flight.ulg"
        shutil.copyfile(run / "flight.ulg", local)
        pyulog.ULog = lambda path, *args, **kwargs: original(str(local), *args, **kwargs)
        sys.argv[0] = str(Path(__file__).with_name("analyze_tracking_window.py"))
        runpy.run_path(sys.argv[0], run_name="__main__")
