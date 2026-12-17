"""Experimental implicit clutch constraints over a frozen vehicle DAE export.

The three active sets retain the source static and sliding capacities. This
adapter is restricted to the recognized BobLib clutch differential equations.
It does not replace the production Modelica component or qualify an FMU.
"""

import re

import numpy as np
from scipy.sparse import csc_matrix


class ImplicitClutch:
    def __init__(self, system, package):
        self.system = system
        self.native_residual = system.residual
        self.interval = None
        self.mode = 0
        self.state = system.state_names.index("driveline.differential.clutch.w_rel")
        source = "\n".join(p.read_text() for p in (package / "_build").glob("model_16dae*.c"))
        self.rows = []
        for prefix in ("0.0 else", "driveline.differential.clutch.sa else"):
            matches = re.findall(
                r"\$DAEres(\d+) = \(if driveline\.differential\.locked then " + re.escape(prefix),
                source,
            )
            if len(matches) != 1:
                raise ValueError("Unrecognized clutch equation structure")
            self.rows.append(int(matches[0]))
        self.names = (
            "driveline.differential.clutch.sa",
            "driveline.differential.clutch.a_relfric",
            "driveline.diffLockTorque",
            "driveline.differential.clutch.tau0_max",
            "driveline.differential.clutch.tau0",
        )
        # Both active-set rows need the union of the original constitutive
        # dependencies, plus the relative-speed column for sticking.
        pattern = csc_matrix(
            (np.ones(len(system.indices), dtype=bool), system.indices, system.indptr),
            shape=(system.nr, system.nr),
        ).tolil()
        columns = set(pattern.rows[self.rows[0]]) | set(pattern.rows[self.rows[1]]) | {self.state}
        for row in self.rows:
            for col in columns:
                pattern[row, col] = True
        pattern = pattern.tocsc()
        graph = (pattern.T @ pattern).tocsr()
        colors = np.zeros(system.nr, dtype=np.int32)
        for col in np.argsort(-np.diff(graph.indptr), kind="stable"):
            used = set(colors[graph.indices[graph.indptr[col] : graph.indptr[col + 1]]])
            color = 1
            while color in used:
                color += 1
            colors[col] = color
        system.indptr, system.indices, system.colors = pattern.indptr, pattern.indices, colors
        system._jacobian_plans.clear()
        system.residual = self.residual

    def residual(self, t, x, derivative, z, inputs=None):
        r = self.native_residual(t, x, derivative, z, inputs)
        sa, acceleration, torque, static, sliding = self.system.read(self.names).values()
        if self.mode == 0:
            r[self.rows[0]] = x[self.state] / self.interval if self.interval else acceleration
            r[self.rows[1]] = sa - torque
        else:
            r[self.rows[0]] = sa
            r[self.rows[1]] = self.mode * sliding - torque
        return r

    def admissible(self, state):
        _, _, torque, static, _ = self.system.read(self.names).values()
        if self.mode == 0:
            return abs(torque) <= static + 1e-7
        return self.mode * state[self.state] >= -1e-9

    def preferred_slip(self):
        torque = self.system.read(("driveline.diffLockTorque",))["driveline.diffLockTorque"]
        return 1 if torque >= 0 else -1
