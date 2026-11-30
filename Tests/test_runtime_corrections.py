"""Experimental solver policies reject unknown sources before touching the output."""
import importlib.util
from pathlib import Path

import pytest

PATH = Path(__file__).resolve().parents[1] / "Tools/native/runtime_corrections.py"
SPEC = importlib.util.spec_from_file_location("runtime_corrections", PATH)
assert SPEC and SPEC.loader
runtime = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runtime)


@pytest.mark.parametrize("solver", ["ida", "cvode"])
def test_unknown_runtime_source_is_rejected_without_creating_output(tmp_path, solver):
    source = tmp_path / "source.c"
    source.write_text("/* A different OpenModelica revision */\n")
    output = tmp_path / "build"
    with pytest.raises(ValueError, match="Unsupported runtime source"):
        runtime.prepare_source(solver, source, output)
    assert not output.exists()


def test_other_compiler_version_is_rejected_before_patching(tmp_path, monkeypatch):
    monkeypatch.setattr(runtime.subprocess, "check_output", lambda *args, **kwargs: "v1.28.0\n")
    monkeypatch.setattr(runtime.sys, "platform", "linux")
    with pytest.raises(ValueError, match="Unsupported OpenModelica installation"):
        runtime.build("ida", tmp_path / "missing.c", tmp_path / "build", tmp_path, "cc")
    assert not (tmp_path / "build").exists()
