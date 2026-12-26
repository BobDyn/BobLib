"""Replay a stop and relaunch that used to fail CVODE at 113/120 seconds.

Compare the BobDIL 120 Hz path with the same linear input trajectory split
into 240 Hz calls. Neither session is reset after initialization.
"""

import tool_paths  # noqa: F401

# isort: split
import argparse
import ctypes as ct
import time
from pathlib import Path
from tempfile import TemporaryDirectory

import lite_dae_outputs as channels
import numpy as np
from check_lite_bobdil_fmu import PLUGIN
from fmpy import extract, read_model_description
from lite.bobdil import COMMANDS, OUTPUTS, host


def targets():
    # Default keyboard rates, with the latest input published at 60 Hz.
    value = np.zeros(3, np.float32)
    held = np.zeros(3)
    tick = 0
    for end, accelerator, brake, steer in [
        (21, 1, 0, -1),
        (41, 0, 1, 0),
        (71, 0, 1, -1),
        (113, 0, 0, 1),
        (155, 1, 0, -1),
        (195, 1, 0, 1),
        (227, 1, 0, -1),
        (240, 1, 0, 0),
    ]:
        key = np.array([accelerator, brake, steer])
        limit = np.array([6, 6, 2.8 if steer else 2.8 * 1.35], np.float32) / 120
        while tick < end:
            value += np.clip(key - value, -limit, limit)
            if tick % 2:
                held = np.array([value[0], value[1], 0.5 * value[2]], float)
            yield held
            tick += 1


def replays(archive, commands, plugin=PLUGIN, subdivisions=(1, 2), paced=False):
    lib = host(plugin)
    lib.bd_set_input_slopes.argtypes = lib.bd_set_real.argtypes
    lib.bd_time.argtypes, lib.bd_time.restype = [ct.c_void_p], ct.c_double
    model = read_model_description(str(archive))
    vr = {v.name: v.valueReference for v in model.modelVariables}

    def refs(names):
        return np.array([vr[n] for n in names], np.uint32)

    inputs, outputs = refs(COMMANDS), refs(OUTPUTS)

    def replay(root, subdivisions):
        binary = root / "binaries/linux64" / (model.coSimulation.modelIdentifier + ".so")
        error = ct.create_string_buffer(2048)
        h = lib.bd_open(
            bytes(binary),
            model.guid.encode(),
            ((root / "resources").as_uri() + "/").encode(),
            error,
            len(error),
        )
        if not h:
            raise RuntimeError(error.value)

        def check(code):
            if code:
                raise RuntimeError(lib.bd_error(h).decode())

        try:
            previous = np.zeros(3)
            check(lib.bd_set_real(h, refs(["initialVel"]), np.zeros(1), 1))
            check(lib.bd_set_real(h, inputs, previous, 3))
            check(lib.bd_initialize(h, 0, 1e-6))
            raw = []
            lateness = []
            origin = time.perf_counter()
            for tick, target in enumerate(commands()):
                if paced:
                    remaining = origin + tick / 120 - time.perf_counter()
                    if remaining > 0:
                        time.sleep(remaining)
                slope = (target - previous) * 120
                start = time.perf_counter()
                for sub in range(subdivisions):
                    u = previous + (target - previous) * (sub / subdivisions)
                    check(lib.bd_set_real(h, inputs, u, 3))
                    check(lib.bd_set_input_slopes(h, inputs, slope, 3))
                    check(lib.bd_step(h, 1 / (120 * subdivisions)))
                if commands is targets and tick == 113:
                    print(
                        f"{subdivisions} substep(s), relaunch {(time.perf_counter() - start) * 1000:.3f} ms"
                    )
                row = np.empty(len(outputs))
                check(lib.bd_get_real(h, outputs, row, len(row)))
                if not np.isfinite(row).all() or abs(lib.bd_time(h) - (tick + 1) / 120) > 1e-10:
                    raise ValueError(f"Invalid output or clock at tick {tick}")
                lateness.append(
                    max(0, time.perf_counter() - origin - (tick + 1) / 120) if paced else 0
                )
                raw.append(row)
                previous = target
            return channels.normalize(dict(zip(OUTPUTS, np.array(raw).T, strict=False))), max(
                lateness
            )
        finally:
            lib.bd_close(h)

    with TemporaryDirectory(prefix="Lite recovery ") as folder:
        extract(str(archive), folder)
        return [replay(Path(folder), n) for n in subdivisions]


def run(archive, plugin=PLUGIN):
    (normal, _), (split, _) = replays(archive, targets, plugin)
    errors = {key: float(max(abs(normal[key] - split[key]))) for key in channels.LIMITS}
    failures = {k: v for k, v in errors.items() if v > channels.LIMITS[k]}
    print("Maximum absolute deviations", errors)
    if failures:
        raise ValueError(f"Recovery mismatch {failures}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    run(**vars(parser.parse_args()))
