"""Validate numeric initialization overrides for the native development screens.

XML editability establishes permission to set a field. Physical propagation still
requires a trajectory or residual activity check for each calibration path.
"""

import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path


def load_overrides(value):
    try:
        result = json.loads(Path(value).read_text())
    except (OSError, ValueError) as error:
        raise argparse.ArgumentTypeError(str(error)) from error
    if not isinstance(result, dict):
        raise argparse.ArgumentTypeError(
            "Overrides must be a JSON object of parameter names and numbers"
        )
    return result


def validate_overrides(source, overrides):
    nodes = {n.get("name"): n for n in ET.parse(source).findall(".//ScalarVariable")}
    result = {}
    for name, value in (overrides or {}).items():
        node = nodes.get(name)
        if node is None:
            raise ValueError(f"Unknown parameter: {name}")
        if (
            node.get("variability") != "parameter"
            or node.get("isValueChangeable") != "true"
            or node.get("isProtected") == "true"
            or node.find("Real") is None
        ):
            raise ValueError(f"Parameter requires a rebuild or is not an editable Real: {name}")
        if (
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
        ):
            raise ValueError(f"Parameter must be a finite number: {name}")
        # The runtime accepts a comma-separated override expression.
        if any(c in name for c in ",=\n\r"):
            raise ValueError(f"Unsupported parameter name: {name!r}")
        result[name] = float(value)
    return result
