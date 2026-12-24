"""pytest cookbook/code: the demos hold what the text says, and text and project are in step."""
import subprocess
import sys
from pathlib import Path

import check_mirror

HERE = Path(__file__).parent


def test_mirror():
    assert check_mirror.check() == []


def test_demos():
    assert subprocess.run([sys.executable, str(HERE / "run_all.py")]).returncode == 0
