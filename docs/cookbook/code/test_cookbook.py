"""pytest docs/cookbook/code: the demos hold what the text says, and text and project are in step."""
import subprocess
import sys
from pathlib import Path

import check_mirror
import pytest

HERE = Path(__file__).parent


def test_mirror():
    assert check_mirror.check() == []


def test_demos():
    assert subprocess.run([sys.executable, str(HERE / "run_all.py")]).returncode == 0


def test_pages():
    pytest.importorskip("markdown_it")
    assert subprocess.run([sys.executable, str(HERE / "build_html.py"), "--check"]).returncode == 0
