"""Conversion rejects unsupported recipes and preserves failed-build evidence."""

import importlib.util
import json
import shutil
from pathlib import Path

import pytest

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


def test_existing_artifacts_are_preserved(tmp_path):
    marker = tmp_path / "manifest.json"
    marker.write_text("previous run")
    with pytest.raises(ValueError, match="empty"):
        convert.convert(convert.recipe(None), tmp_path, 1)
    assert marker.read_text() == "previous run"


def test_failed_extraction_never_certifies_an_artifact(tmp_path, monkeypatch):
    root = tmp_path / "repo"
    (root / "BobLib").mkdir(parents=True)
    (root / "BobLib/package.mo").write_text("package BobLib end BobLib;")
    prototypes = root / "Tools/lite/models"
    prototypes.mkdir(parents=True)
    for name in ("RealTimeActuation.mo", "RealTimeActuationReference.mo"):
        (prototypes / name).write_text("within;")
    (root / "Tests").mkdir()
    for name in ("compare_full_coordinate_vehicles.py", "benchmark_coordinate_runtime.py"):
        (root / "Tests" / name).write_text("")
    monkeypatch.setattr(convert, "ROOT", root)
    monkeypatch.setattr(convert.subprocess, "check_output", lambda *a, **kw: "test compiler")

    def fail(*args):
        raise RuntimeError("infeasible geometry")

    monkeypatch.setattr(convert, "extract", fail)
    output = tmp_path / "artifact"
    with pytest.raises(RuntimeError, match="infeasible"):
        convert.convert(convert.recipe(None), output, 1)
    manifest = json.loads((output / "manifest.json").read_text())
    assert manifest["status"] == "failed"
    assert manifest["stage"] == "extract_maps"
    assert manifest["real_time_qualified"] is False
    assert not (output / "BobLibLite.mo").exists()


def test_snapshot_cannot_be_inside_source_package(tmp_path, monkeypatch):
    monkeypatch.setattr(convert, "ROOT", tmp_path)
    output = tmp_path / "BobLib/generated"
    with pytest.raises(ValueError, match="outside"):
        convert.convert(convert.recipe(None), output, 1)
    assert not output.exists()


@pytest.mark.skipif(shutil.which("omc") is None, reason="OpenModelica required")
def test_export_is_repeatable_and_responds_to_geometry(tmp_path):
    maps = []
    for name in ("baseline", "repeat", "changed"):
        output = tmp_path / name
        sources = output / "sources"
        sources.mkdir(parents=True)
        (sources / "BobLib").symlink_to(convert.ROOT / "BobLib", target_is_directory=True)
        shutil.copy2(convert.ROOT / "Tools/lite/models/RealTimeActuation.mo", sources)
        config = convert.recipe(None)
        if name == "changed":
            config["pVehicle"] = {"chassis": {"frontAxle": {"actuation": {
                "shockMount": [-0.020673469702, 0.247847085458, 0.562456926868]}}}}
        maps.append(convert.extract(output, config))
    assert maps[0] == maps[1]
    assert maps[2]["rear"] == maps[0]["rear"]
    assert abs(maps[2]["front"][32][0][0] - maps[0]["front"][32][0][0]) > 1e-4
