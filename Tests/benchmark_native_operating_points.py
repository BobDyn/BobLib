"""Research quasi-steady solves of the coupled native vehicle DAE.

Uses the existing 49-state constant-curvature closure, with algebraic variables
explicit in the Newton system. Native event iteration selects friction modes
between continuous solves; physical checks reject inadmissible roots.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import time
from pathlib import Path

import numpy as np
from benchmark_python_ggv import acceleration_targets
from benchmark_python_operating_points import OUTPUTS, SHAFTS, check_state_layout
from scipy.sparse import csc_matrix, diags, hstack, vstack
from scipy.sparse.linalg import splu

GAUGES = np.array([0, 4, 8, 9, 16, 22, 28, 40, 44, 45])


class NativeTrim:
    def __init__(self, system, package, speed):
        self.s, self.speed = system, speed
        if not np.isfinite(speed) or speed <= 0:
            raise ValueError("Native vehicle trim requires a positive finite speed")
        if system.input_names != (
            "acceleratorPedalCommand",
            "brakePedalCommand",
            "steeringAngleCommand",
        ):
            raise ValueError("Unsupported native vehicle input ordering")
        check_state_layout(system.state_names)
        self.reference = system.initial_state.copy()
        self.locked = bool(
            system.read(["driveline.differential.locked"])["driveline.differential.locked"]
        )
        self.free = np.r_[GAUGES, [34, 42], [41] if self.locked else []].astype(int)
        self.nr = system.nr
        self.size = self.nr + len(self.free) + 3
        self.output_names = OUTPUTS + SHAFTS + ["motor.motor.rpm"]
        layout = getattr(system, "_native_trim_structure", None)
        if layout is not None and layout[0] == Path(package).resolve():
            _, self.dependencies, self.zindex, self.shaft_columns = layout
        else:
            info = json.loads((Path(package) / "_build/model_info.json").read_text())
            self.dependencies = {}
            for eq in info["equations"]:
                if eq.get("section") == "residuals":
                    for name in eq.get("defines", []):
                        self.dependencies.setdefault(name, set()).update(eq.get("uses", []))
            self.zindex = {name: i for i, name in enumerate(system.algebraic_names)}
            self.shaft_columns = sorted(
                set.union(*(self.zdependencies(name, set()) for name in SHAFTS))
            )
            # Compiler structure is immutable across speed and friction modes;
            # references, free derivatives and mode state remain per trim.
            system._native_trim_structure = (Path(package).resolve(), self.dependencies,
                                              self.zindex, self.shaft_columns)
        self.ax = self.ay = 0.0
        self.calls = 0
        self.max_rpm = system.read(["pVehicle.motor.rpm_max_peak"])["pVehicle.motor.rpm_max_peak"]
        self.friction_ratio = system.read(["driveline.differential.frictionRatio"])[
            "driveline.differential.frictionRatio"
        ]

    def zdependencies(self, name, visited):
        if name in self.zindex:
            return {self.zindex[name]}
        if name in visited:
            return set()
        visited = visited | {name}
        if name in self.dependencies:
            return set.union(
                set(), *(self.zdependencies(n, visited) for n in self.dependencies[name])
            )
        variable = self.s._variables.get(name, {})
        if "aliasVariable" in variable:
            return self.zdependencies(variable["aliasVariable"], visited)
        if (
            name in self.s.state_names
            or name.startswith("der(")
            or name == "time"
            or variable.get("classType", "").endswith("Par")
            or variable.get("variability") in ("discrete", "parameter", "constant")
            or name in self.s.input_names
        ):
            return set()
        raise ValueError(f"Unresolved output dependency: {name}")

    def unpack(self, y):
        x, z = y[:49], y[49 : self.nr]
        pedal, steering, rate = y[-3:]
        dx = np.zeros(49)
        qdot, qddot, acc = acceleration_targets(x, self.speed, self.ax, rate)
        dx[2:5], dx[5:8], dx[11:14] = qdot, qddot, acc
        spin = np.array([17, 23, 29, 35, 41, 43])
        dx[spin] = self.ax / self.speed * x[spin]
        dx[self.free] = y[self.nr : -3]
        u = np.array([max(pedal, 0), max(-pedal, 0), steering])
        return x, dx, z, u, qdot

    def residual(self, y, *, trial=False):
        return self._residual_from_unpacked(y, self.unpack(y), trial=trial)

    def _residual_from_unpacked(self, y, unpacked, *, trial=False):
        self.calls += 1
        x, dx, z, u, qdot = unpacked
        evaluate = self.s.trial_residual if trial else self.s.residual
        residual = evaluate(0, x, dx, z, u)
        out = self.s.read(SHAFTS)
        constraints = [*(x[GAUGES] - self.reference[GAUGES]), *(out[n] for n in SHAFTS)]
        if self.locked:
            constraints.append(x[41])
        constraints += [
            np.linalg.norm(x[11:13]) - self.speed,
            y[-1] * self.speed - self.ay,
            x[7] - qdot[2],
        ]
        return np.r_[residual, constraints]

    def jacobian(self, y, base):
        x, dx, z, u, qdot = self.unpack(y)
        if hasattr(self.s, "algebraic_jacobian"):
            algebraic = self.s.algebraic_jacobian(0, x, dx, z, u)
        else:
            # Previously exported packages remain usable without a rebuild.
            algebraic = self.s.jacobian(0, x, dx, z, u)[:, 49:]
        dependency_trials = hasattr(self.s, "prepare_trials")
        if dependency_trials:
            self.s.prepare_trials(0, x, dx, z, u)
        bottom = np.zeros((self.size - self.nr, self.s.nz))
        for k in self.shaft_columns:
            h = 1e-6 * max(1, abs(y[49 + k]))
            shifted = y.copy()
            shifted[49 + k] += h
            unpacked = (x, dx, shifted[49:self.nr], u, qdot)
            bottom[:, k] = (self._residual_from_unpacked(
                shifted, unpacked, trial=dependency_trials)[self.nr:] - base[self.nr:]) / h
        indices = [*range(49), *range(self.nr, self.size)]
        columns = np.empty((self.size, len(indices)), order="F")
        # Only these state coordinates affect the imposed kinematic derivatives.
        # Other columns reuse the identical baseline vectors, not a previous root.
        kinematic_states = {2, 3, 4, 11, 12, 13, 17, 23, 29, 35, 41, 43}
        for column, k in enumerate(indices):
            h = 1e-6 * max(0.01, abs(y[k]))
            shifted = y.copy()
            shifted[k] += h
            if k in kinematic_states or k == self.size-1:
                value = self.residual(shifted, trial=dependency_trials)
            else:
                trial_dx, trial_u = dx, u
                if self.nr <= k < self.size-3:
                    trial_dx = dx.copy()
                    trial_dx[self.free[k-self.nr]] = shifted[k]
                elif k == self.size-3:
                    trial_u = np.array([max(shifted[k], 0), max(-shifted[k], 0), y[-2]])
                elif k == self.size-2:
                    trial_u = u.copy()
                    trial_u[2] = shifted[k]
                value = self._residual_from_unpacked(
                    shifted, (shifted[:49], trial_dx, z, trial_u, qdot),
                    trial=dependency_trials)
            columns[:, column] = (value - base) / h
        # Construct two sparse blocks once instead of a sparse object per column.
        return hstack(
            [csc_matrix(columns[:, :49]), vstack([algebraic, csc_matrix(bottom)]),
             csc_matrix(columns[:, 49:])], format="csc"
        )

    def seed(self, braking=False):
        x = self.s.initial_state.copy()
        x[48] = -1.0 if braking else 1.0
        u = [0.0, 0.02, 0.0] if braking else [0.02, 0.0, 0.0]
        point = self.s.solve_consistent(x=x, inputs=u)
        self.s.update_mode(0, point["x"], point["xdot"], point["z"], u)
        return np.r_[
            point["x"], point["z"], point["xdot"][self.free], -0.02 if braking else 0.02, 0.0, 0.0
        ]

    def solve(self, seed, ax, ay, budget=30):
        self.ax, self.ay, self.calls = ax, ay, 0
        y = seed.copy()
        started = time.perf_counter()
        error = None
        iterations = 0
        factor = None
        factorizations = 0
        age = 0
        try:
            for iteration in range(40):
                iterations = iteration
                r = self.residual(y)
                if np.max(abs(r)) < 1e-6:
                    break
                if time.perf_counter() - started > budget:
                    raise TimeoutError("Native trim budget exceeded")
                if factor is None:
                    jac = self.jacobian(y, r)
                    scale = 1 / np.maximum(1, abs(jac).max(axis=1).toarray().ravel())
                    factor = splu((diags(scale) @ jac).tocsc())
                    factorizations += 1
                    age = 0
                step = factor.solve(-scale * r)
                merit = np.linalg.norm(scale * r)
                for alpha in (1, 0.5, 0.25, 0.125, 0.0625, 0.03125, 0.015625, 0.0078125):
                    trial = y + alpha * step
                    rr = self.residual(trial)
                    if np.max(abs(rr)) < 1e-6 or np.linalg.norm(scale * rr) < merit:
                        y = trial
                        age += 1
                        if np.linalg.norm(scale * rr) > 0.5 * merit or alpha < 1 or age >= 6:
                            factor = None
                        break
                else:
                    if age:
                        factor = None
                        continue
                    raise RuntimeError("Line search failed with fresh Jacobian")
        except (RuntimeError, ValueError, TimeoutError) as exc:
            error = str(exc)
        residual = self.residual(y)
        out = self.s.read(self.output_names)
        torque, cap, slip = (
            out["driveline.differential." + n] for n in ("T_lock", "capacity", "dw")
        )
        mode_valid = (
            (abs(torque) <= cap + 1e-5 and abs(slip) < 1e-6)
            if self.locked
            else torque * slip <= 1e-8 and abs(abs(torque) - self.friction_ratio * cap) < 1e-4
        )
        physical = (
            mode_valid
            and abs(y[-3]) <= 1 + 1e-7
            and abs(y[-2]) <= np.deg2rad(120) + 1e-7
            and min(out[n] for n in ("Fz_FL", "Fz_FR", "Fz_RL", "Fz_RR")) >= 0
            and min(y[i] for i in (17, 23, 29, 35)) >= -1e-6
            and abs(out["motor.motor.rpm"]) <= self.max_rpm + 1e-3
        )
        row = dict(
            ax=ax,
            ay=ay,
            speed=self.speed,
            wall_s=time.perf_counter() - started,
            iterations=iterations,
            residual_max=float(np.max(abs(residual))),
            locked=self.locked,
            mode_valid=bool(mode_valid),
            error=error,
            accepted=bool(np.max(abs(residual)) < 1e-6 and physical),
            outputs=out,
            controls=y[-3:].tolist(),
            state=np.r_[y[:49],y[-3:]].tolist(),
            evaluations=self.calls,
            factorizations=factorizations,
        )
        return y, row


def solve_with_modes(trim, seed, ax, ay, package):
    started = time.perf_counter()
    attempts = []
    for _ in range(6):
        candidate, row = trim.solve(seed, ax, ay)
        attempts.append(row)
        if row["residual_max"] >= 1e-6:
            row["accepted"] = False
            break
        before = trim.s.mode_signature()
        x, dx, z, u, _ = trim.unpack(candidate)
        reset = trim.s.update_mode(0, x, dx, z, u)
        after = trim.s.mode_signature()
        row["state_reset_max"] = float(np.max(abs(reset - x)))
        row["mode_before"], row["mode_after"] = before, after
        row["post_event_residual_max"] = float(max(abs(trim.residual(candidate))))
        if (
            before == after
            and row["state_reset_max"] == 0
            and row["post_event_residual_max"] < 1e-6
        ):
            break
        reference = trim.reference.copy()
        trim = NativeTrim(trim.s, package, trim.speed)
        trim.reference = reference
        seed = np.r_[reset, z, dx[trim.free], candidate[-3:]]
    else:
        row["accepted"] = False
        row["error"] = "Discrete mode did not stabilize"
    summary = dict(row)
    summary["attempts"] = attempts
    summary["total_wall_s"] = time.perf_counter() - started
    return trim, candidate, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("package", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--speed", type=float, default=15)
    parser.add_argument("--braking", action="store_true")
    parser.add_argument("--targets", type=float, nargs="+", help="Sequence of ax ay pairs in m/s2")
    parser.add_argument("--continuation-speeds", type=float, nargs="+",
                        help="Continue accepted states to these speeds after the initial cases")
    args = parser.parse_args()
    if args.continuation_speeds and (not np.isfinite(args.continuation_speeds).all()
                                    or min(args.continuation_speeds) <= 0):
        parser.error("Continuation speeds must be finite and positive")
    if args.targets and (len(args.targets) % 2 or not np.isfinite(args.targets).all()):
        parser.error('--targets requires finite ax ay pairs')
    args.output.mkdir(parents=True, exist_ok=False)
    spec = importlib.util.spec_from_file_location(
        "native_dae_runtime", args.package / "_runtime.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    system = module.System(args.package, overrides={"initialVel": args.speed})
    trim = NativeTrim(system, args.package, args.speed)
    started = time.perf_counter()
    seed = trim.seed(braking=args.braking)
    seed_s = time.perf_counter() - started
    rows = []
    cases = (
        [(-1, 0), (-2, 0), (-1, 1), (-1, 2)]
        if args.braking
        else [(0, 0), (1, 0), (0, 1), (0, 2), (0, 4), (1, 4)]
    )
    if args.targets:
        cases = list(zip(args.targets[::2], args.targets[1::2], strict=True))
    for speed in [args.speed, *(args.continuation_speeds or [])]:
        ratio = speed / trim.speed
        # Predictor only; all states and algebraics are corrected by the DAE.
        seed[[11, 12, 13, 17, 23, 29, 35, 41, 43]] *= ratio
        seed[[5, 6, 7]] /= ratio
        seed[-1] /= ratio
        trim.speed = speed
        for ax, ay in cases:
            trim, candidate, row = solve_with_modes(trim, seed, ax, ay, args.package)
            row["seed_s"] = seed_s
            rows.append(row)
            np.savez(args.output / f"point_{len(rows)}.npz", y=candidate)
            if row["accepted"]:
                seed = candidate
            print(json.dumps(row), flush=True)
            (args.output / "report.json").write_text(json.dumps(rows, indent=2))
            if not row["accepted"]:
                # A failed event/continuous solve may leave a different active mode.
                # Do not reuse an earlier state's coordinates in that new mode.
                return



if __name__ == "__main__":
    main()
