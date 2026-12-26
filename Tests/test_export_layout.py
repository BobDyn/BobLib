"""The supported command paths must work without a checkout of the test suite."""
import shutil
import subprocess
import sys
from pathlib import Path


def test_standalone_export_tools(tmp_path):
    tools = tmp_path / "Tools"
    shutil.copytree(Path(__file__).resolve().parents[1] / "Tools", tools,
                    ignore=shutil.ignore_patterns("__pycache__"))
    for command in ["export_native_ymd.py", "native/native_ymd.py", "build_lite.py"]:
        subprocess.run([sys.executable, "-E", tools / command, "--help"], cwd=tmp_path, check=True)
    # Exercise stage discovery without compiling a vehicle in the Python-only job.
    subprocess.run([sys.executable, "-I", "-c", """
import sys
from pathlib import Path
from unittest.mock import patch

tools = Path.cwd() / "Tools"
sys.path.insert(0, str(tools))
import build_lite_direct as builder
from lite.bobdil import COMMANDS, OUTPUTS

assert "handwheelTorque" in OUTPUTS and "steeringAngleCommand" in COMMANDS
with patch.object(builder.subprocess, "run") as launch:
    builder.translate(Path("work"), builder.DEFAULT_EXPORTER)
    assert launch.called
    for call in launch.call_args_list:
        path = Path(call.args[0][1])
        assert path.is_relative_to(tools) and path.is_file(), path
"""], cwd=tmp_path, check=True)
