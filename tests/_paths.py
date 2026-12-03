"""Shared setup for the tests: finds the repo's folders and a scratch folder for test output."""
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for sub in ("tests", "tracker", "cad/source"):
    p = str(ROOT / sub)
    if p not in sys.path:
        sys.path.insert(0, p)

TMP = str(Path(tempfile.gettempdir()) / "hand_controller_tests")   # test output goes here, never into tracker/
Path(TMP).mkdir(exist_ok=True)
