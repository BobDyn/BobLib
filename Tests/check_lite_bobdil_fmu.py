"""Replay the extracted archive through the BobDIL Linux plugin at 120 Hz."""

import argparse
import ctypes as ct
import json
import os
import tempfile
import time
from contextlib import ExitStack
from pathlib import Path

import lite_dae_outputs as channels
import numpy as np
from build_lite_direct_fmu import DIL, REACTIONS, sha
from fmpy import extract, read_model_description
from lite_reference import CASES

ROOT = Path(__file__).resolve().parents[1]
PLUGIN = Path(os.environ.get("BOBDIL_PLUGIN", ROOT.parent / "BobDIL/build/native/libbobdil_fmi.so"))
COMMANDS = ["acceleratorPedalCommand", "brakePedalCommand", "steeringAngleCommand"]
OUTPUTS = list(dict.fromkeys(DIL + REACTIONS + list(channels.RAW_NAMES)))


def host(plugin):
    lib = ct.CDLL(str(plugin))
    void, string, real = ct.c_void_p, ct.c_char_p, ct.c_double
    lib.bd_open.argtypes = [string, string, string, string, ct.c_int]
    lib.bd_open.restype = void
    lib.bd_initialize.argtypes = [void, real, real]
    lib.bd_close.argtypes = [void]
    lib.bd_close.restype = None
    lib.bd_step.argtypes = [void, real]
    lib.bd_error.argtypes = [void]
    lib.bd_error.restype = string
    for fn in (lib.bd_get_real, lib.bd_set_real):
        fn.argtypes = [
            void,
            np.ctypeslib.ndpointer(np.uint32, 1, flags="C_CONTIGUOUS"),
            np.ctypeslib.ndpointer(np.float64, 1, flags="C_CONTIGUOUS"),
            ct.c_int,
        ]
    return lib


def ramp_endpoints(targets, ticks):
    """Map each handwheel target to the endpoint of the next communication step."""
    if ticks in (0, 1):
        return targets
    if ticks != 2:
        raise ValueError("Unsupported ramp duration")
    applied = targets.copy()
    column = COMMANDS.index("steeringAngleCommand")
    applied[:, column] = 0.5 * (targets[:, column] + np.r_[0.0, targets[:-1, column]])
    return applied


def run(
    archive,
    output,
    plugin=PLUGIN,
    varying=False,
    cycles=1,
    worker_cpu=False,
    linear=False,
    steering_ramp=False,
):
    if cycles < 1 or (cycles != 1 and not varying):
        raise ValueError("Positive cycle counts above one require --varying")
    ticks = 2 if steering_ramp else int(linear)
    linear = bool(ticks)
    output.mkdir(parents=True, exist_ok=False)
    lib = host(plugin)
    model = read_model_description(str(archive))
    if linear:
        if not model.coSimulation.canInterpolateInputs:
            raise ValueError("FMU requires held commands")
        lib.bd_set_input_slopes.argtypes = lib.bd_set_real.argtypes
        lib.bd_set_input_slopes.restype = ct.c_int
    vr = {v.name: v.valueReference for v in model.modelVariables}
    default_speed = float(next(v.start for v in model.modelVariables if v.name == "initialVel"))

    def refs(names):
        return np.array([vr[n] for n in names], np.uint32)

    inputs = refs(COMMANDS)
    outputs = refs(OUTPUTS)
    result = dict(
        archive_sha256=sha(archive),
        plugin_sha256=sha(plugin),
        cases=[],
        unity_qualified=False,
        scope=__doc__,
        linear=linear,
        steering_ramp_ticks=ticks,
        command_policy=[
            "Zero-order hold of samples at the beginning of each interval",
            "Linear ramp from previous sample to current sample in one tick",
            "Two-tick steering ramp and one-tick pedal ramps",
        ][ticks],
    )
    with tempfile.TemporaryDirectory(prefix="BobDIL test ") as folder:
        extract(str(archive), folder)
        binary = Path(folder) / "binaries/linux64" / f"{model.coSimulation.modelIdentifier}.so"
        uri = (Path(folder) / "resources").as_uri() + "/"
        cases = (
            CASES if not varying else [("slalom", 10 * cycles, 0, 0, 0, None, {"initialVel": 0.0})]
        )
        for name, duration, accel, brake, steer, _, overrides in cases:
            message = ct.create_string_buffer(2048)
            instance = lib.bd_open(
                bytes(binary), model.guid.encode(), uri.encode(), message, len(message)
            )
            if not instance:
                raise RuntimeError(message.value)

            def check(status, instance=instance):
                if status:
                    raise RuntimeError(lib.bd_error(instance).decode())

            total = duration * 120
            raw = np.empty((total + 1, len(outputs)))
            timing = np.empty((total, 2))
            controls = np.clip((np.arange(total) / 120 - 0.01) / 0.01, 0, 1)[:, None] * np.array(
                [accel, brake, steer]
            )
            if varying:
                # Repeat the identical commands from rest without resetting the FMU.
                t = (np.arange(total) % 1200) / 120
                controls[:, 0] = np.interp(
                    t, [0, 0.5, 3, 4, 5, 6, 7, 7.5, 10], [0, 0.30, 0.25, 0, 0, 0.2, 0.1, 0, 0]
                )
                controls[:, 1] = np.interp(
                    t, [0, 4, 4.2, 4.8, 5, 7.5, 8, 10], [0, 0, 0.18, 0.15, 0, 0, 0.35, 0.35]
                )
                controls[:, 2] = 0.10 * np.sin(2 * np.pi * 0.55 * t) * np.clip(t - 0.5, 0, 1)
            applied = ramp_endpoints(controls, ticks)
            failed = None
            completed = 0
            sched = None
            handles = ExitStack()
            sched_stats = np.empty((total + 1, 2), dtype=np.int64)

            def sample_worker(index, sched, sched_stats=sched_stats):
                sched.seek(0)
                # Linux schedstat records running time and runnable time
                # spent waiting for a CPU in nanoseconds.
                sched_stats[index] = sched.read(128).split()[:2]

            try:
                children = Path("/proc/thread-self/children")
                if worker_cpu:
                    prior = set(children.read_text().split())
                if overrides:
                    check(
                        lib.bd_set_real(
                            instance,
                            refs(overrides),
                            np.array(list(overrides.values()), float),
                            len(overrides),
                        )
                    )
                check(lib.bd_set_real(instance, inputs, np.zeros(3), 3))
                check(lib.bd_initialize(instance, 0, 1e-6))
                check(lib.bd_get_real(instance, outputs, raw[0], len(outputs)))
                if worker_cpu:
                    (pid,) = set(children.read_text().split()) - prior
                    sched = handles.enter_context(
                        Path("/proc", pid, "schedstat").open("rb", buffering=0)  # noqa: SIM115 - owned by ExitStack
                    )
                    sample_worker(0, sched)
                previous = np.zeros(3)
                origin = time.perf_counter()
                for i, u in enumerate(applied):
                    left = origin + i / 120 - time.perf_counter()
                    if left > 0:
                        time.sleep(left)
                    begin = time.perf_counter()
                    if linear:
                        check(lib.bd_set_real(instance, inputs, previous, 3))
                        check(
                            lib.bd_set_input_slopes(instance, inputs, (u - previous) / (1 / 120), 3)
                        )
                        previous = u
                    else:
                        check(lib.bd_set_real(instance, inputs, u, 3))
                    check(lib.bd_step(instance, 1 / 120))
                    check(lib.bd_get_real(instance, outputs, raw[i + 1], len(outputs)))
                    end = time.perf_counter()
                    timing[i] = [end - begin, max(0, end - origin - (i + 1) / 120)]
                    if sched:
                        sample_worker(i + 1, sched)
                    completed += 1
            except RuntimeError as exc:
                failed = str(exc)
            finally:
                handles.close()
                lib.bd_close(instance)
            raw = raw[: completed + 1]
            timing = timing[:completed]
            axes = raw[:, 3:9].reshape(-1, 2, 3)
            geometry = bool(
                np.all(np.isfinite(raw))
                and np.max(abs(axes @ axes.transpose(0, 2, 1) - np.eye(2))) < 1e-6
            )
            lag = timing[:, 1] * 1000
            case = dict(
                case=name,
                steps=completed,
                requested=total,
                failure=failed,
                valid_pose=geometry,
                compute_s=float(timing[:, 0].sum()),
                max_lag_ms=float(max(lag, default=0)),
                misses_20ms=int(sum(lag > 20)),
                misses_25ms=int(sum(lag > 25)),
                end_speed=float(raw[-1, 9]),
            )
            case["paced_passed"] = bool(completed == total and geometry and not case["misses_25ms"])
            diagnostic = {}
            if worker_cpu and completed:
                # The worker blocks on the parent between requests. The delta
                # in kernel runtime covers its work since the previous reply.
                runtime, queued = np.diff(sched_stats[: completed + 1], axis=0).T * 1e-9
                diagnostic["worker_cpu_s"] = runtime
                diagnostic["worker_queued_s"] = queued
                late = int(lag.argmax())
                on_time = np.flatnonzero(lag[:late] == 0)
                start = int(on_time[-1] + 1) if len(on_time) else 0
                window = slice(start, late + 1)
                case["peak_window"] = dict(
                    first_tick=start + 1,
                    last_tick=late + 1,
                    budget_ms=(late + 1 - start) * 1000 / 120,
                    call_ms=float(sum(timing[window, 0]) * 1000),
                    worker_ms=float(sum(runtime[window]) * 1000),
                    queued_ms=float(sum(queued[window]) * 1000),
                )
                peak = int(np.argmax(timing[:, 0]))
                case.update(
                    worker_cpu_s=float(runtime.sum()),
                    max_worker_ms=float(runtime.max() * 1000),
                    longest_step_ms=float(timing[peak, 0] * 1000),
                    worker_at_longest_ms=float(runtime[peak] * 1000),
                    longest_step=peak + 1,
                    max_nonworker_ms=float(np.max(timing[:, 0] - runtime) * 1000),
                )
            np.savez(
                output / (name + ".npz"),
                raw=raw,
                output_names=OUTPUTS,
                commands=controls,
                timing=timing,
                initial_velocity=float(overrides.get("initialVel", default_speed)),
                linear=linear,
                steering_ramp_ticks=ticks,
                **diagnostic,
            )
            case["trace_sha256"] = sha(output / (name + ".npz"))
            result["cases"].append(case)
            print(case, flush=True)
    result["passed"] = all(r["paced_passed"] for r in result["cases"])
    (output / "plugin.json").write_text(json.dumps(result, indent=2) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("archive", "output"):
        parser.add_argument(key, type=Path)
    parser.add_argument("--plugin", type=Path, default=PLUGIN)
    parser.add_argument("--varying", action="store_true")
    policy = parser.add_mutually_exclusive_group()
    policy.add_argument(
        "--linear", action="store_true", help="Apply the latest sample over one 120 Hz interval"
    )
    policy.add_argument(
        "--steering-ramp", action="store_true", help="Use two ticks for steering and one for pedals"
    )
    parser.add_argument(
        "--worker-cpu",
        action="store_true",
        help="Sample Linux worker thread CPU time after each reply",
    )
    parser.add_argument(
        "--cycles", type=int, default=1, help="Ten-second slalom cycles in one FMU session"
    )
    raise SystemExit(0 if run(**vars(parser.parse_args()))["passed"] else 1)
