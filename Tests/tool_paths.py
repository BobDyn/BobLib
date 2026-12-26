"""Expose the shipped command modules to standalone validation scripts."""

import sys
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1] / "Tools"
for directory in (TOOLS, TOOLS / "native", TOOLS / "lite"):
    if str(directory) not in sys.path:
        sys.path.insert(0, str(directory))
