"""The Lite build selects one exporter and rejects unsupported recipes."""

import importlib.util
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Tools"))

SPEC = importlib.util.spec_from_file_location(
    "build_lite", Path(__file__).resolve().parents[1] / "Tools/build_lite.py")
convert = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(convert)


@pytest.mark.parametrize("value", [float("nan"), float("inf"), "Modelica.Math.sin(1)", [], None])
def test_rejects_nonfinite_or_executable_calibration(value):
    with pytest.raises(ValueError):
        convert.modifiers({"chassis": {"mass": value}})


@pytest.mark.parametrize("data", [
    {"vehicle": "Custom.Vehicle"}, {"schema_version": 2},
    {"front": "direct"}, {"pVehicle": {"x); end Vehicle;": 1}},
    {"pInitialization": "a string"},
])
def test_rejects_unknown_architecture_and_bad_schema(tmp_path, data):
    path = tmp_path / "recipe.json"
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        convert.recipe(path)


def test_nested_calibration_is_order_independent():
    a = {"chassis": {"frame": {"complianceEnabled": False}, "frontAxle": {"table": [[0, 1], [2, 3]]}}}
    b = {"chassis": {"frontAxle": {"table": [[0, 1], [2, 3]]}, "frame": {"complianceEnabled": False}}}
    assert convert.modifiers(a) == convert.modifiers(b)
    assert "table={{0,1},{2,3}}" in convert.modifiers(a)
    assert "complianceEnabled=false" in convert.modifiers(a)


def test_default_build_is_the_shared_exporters_compact_vehicle(tmp_path, monkeypatch):
    import export_fmu

    calls = []
    monkeypatch.setattr(export_fmu, "build", lambda *args, **options: calls.append((args, options)))
    monkeypatch.setattr("sys.argv", ["build_lite.py", "--output", str(tmp_path), "--jobs", "2"])
    convert.main()
    layout = export_fmu.DEFAULTS
    assert calls == [
        ((layout["front"], layout["rear"], tmp_path, 2), {"implementation": "compact"})
    ]


@pytest.mark.parametrize("option", [
    ["--config", "recipe.json"], ["--low-speed-relaxation"], ["--dae-exporter", "tool.py"],
])
def test_direct_options_do_not_reach_the_shared_exporter(option, monkeypatch, capsys):
    monkeypatch.setattr("sys.argv", ["build_lite.py", *option])
    with pytest.raises(SystemExit):
        convert.main()
    assert "requires --direct-fmu" in capsys.readouterr().err
