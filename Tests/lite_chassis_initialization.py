"""Research fast-equilibrium initialization along the coupled chassis velocity direction."""

import numpy as np


def initialize(system, x, dx, z, inputs):
    names = [f"chassis.core.velocity[{i}]" for i in range(1, 4)]
    names += [f"chassis.core.omega[{i}]" for i in range(1, 4)]
    names += [f"chassis.core.qd[{i}]" for i in range(1, 5)] + ["chassis.torsion.w_rel"]
    columns = [list(system.state_names).index(n) for n in names]
    matrix_names = [f"chassis.core.massMatrix[{i},{j}]" for i in range(1, 12) for j in range(1, 12)]
    system.residual(0, x, dx, z, inputs)
    mass = np.array(list(system.read(matrix_names).values())).reshape(11, 11)
    metadata = system.metadata["chassis_schur"]
    assembled = metadata.get("assembled_steering_reaction", False)
    if assembled:
        rack = np.array(
            list(system.read([f"chassis.core.massMatrix[12,{i}]" for i in range(1, 12)]).values())
        )
        ratio = system.read(["chassis.steeringGear.ratio"])["chassis.steeringGear.ratio"]
        mass[3] -= rack / ratio
    unit = np.zeros(11)
    unit[-1] = 1
    direction = np.linalg.solve(mass, unit)
    direction /= direction[-1]
    gamma = 1 / np.linalg.solve(mass, unit)[-1]
    row = system.metadata["chassis_schur"]["row"]
    acceleration_column = list(system.algebraic_names).index("chassis.core.acceleration[11]")
    native_residual = system.residual

    def full_mass_residual(t, state, derivative, algebraic, commands=None):
        residual = native_residual(t, state, derivative, algebraic, commands)
        if not metadata.get("original_residual_is_full", False):
            residual[row] += gamma * algebraic[acceleration_column]
        return residual

    origin = x.copy()
    amplitude = 0.0
    calls = 0

    def evaluate(value):
        nonlocal calls
        trial = origin.copy()
        trial[columns] += value * direction
        system.residual = full_mass_residual
        try:
            solved = system.solve_consistent(
                0, x=trial, xdot=dx, z=z, inputs=inputs, tolerance=1e-8, max_iterations=40
            )
        finally:
            system.residual = native_residual
        calls += 1
        return float(
            system.read(["chassis.core.acceleration[11]"])["chassis.core.acceleration[11]"]
        ), solved

    for _iteration in range(12):
        acceleration, solved = evaluate(amplitude)
        if abs(acceleration) < 1e-7:
            break
        increment = 1e-6
        after, _ = evaluate(amplitude + increment)
        slope = (after - acceleration) / increment
        if not np.isfinite(slope) or abs(slope) < 1e-8:
            raise ValueError("Unresolved fast-equilibrium direction")
        amplitude -= acceleration / slope
        if abs(amplitude) * np.max(abs(direction)) > 1e-3:
            raise ValueError(
                "Fast-equilibrium initialization exceeds the research adjustment bound"
            )
    else:
        raise ValueError("Fast-equilibrium initialization did not converge")
    final = solved["x"]
    delta = final - origin
    solved = system.solve_consistent(
        0,
        x=final,
        xdot=solved["xdot"],
        z=solved["z"],
        inputs=inputs,
        tolerance=1e-8,
        max_iterations=40,
    )
    return (
        final,
        solved["xdot"],
        solved["z"],
        dict(
            scope=__doc__,
            amplitude=amplitude,
            direction=dict(zip(names, map(float, direction), strict=False)),
            state_adjustments={n: float(delta[c]) for n, c in zip(names, columns, strict=False)},
            maximum_state_adjustment=float(np.max(abs(delta))),
            fast_acceleration=acceleration,
            consistency_calls=calls,
            maximum_retained_mass_row_change=float(np.max(abs(mass[:10] @ delta[columns]))),
            retained_rows_are_physical_momenta=not assembled,
            physical_initialization_qualified=False,
        ),
    )
