# Selectable drivetrain approximations

The default `RearFinalDriveDifferential` retains compliant halfshafts.
`rigidHalfshafts=true` removes torsional windup while retaining shaft inertia,
differential selection, brake attachment and carrier reaction transport.
The connected wheel assembly supplies shared-coordinate initialization.
`RigidShaft` imposes equal flange angles and lets the surrounding assembly
solve the reaction torque. It introduces no independent dynamic state.

`SampledAxleDynamics` is a separate signal-level component. It holds drive,
road and brake inputs over each sample interval and advances two wheel speeds
using backward Euler. `reflectedAxleInertia` includes cross-wheel coupling from
carrier and upstream rotor inertia. `differentialCapacity` uses the existing
preload, drive/coast and torque-bias calibration conventions.

`advanceAxle` checks up to 27 friction modes and solves systems of order at most
two. Brakes share static and sliding capacity. The clutch differential retains
its configured sliding/static ratio. The locked variant constrains equal speeds.
At rest, a feasible minimum-norm reaction prevents artificial internal preload.

These choices have different physical scope. The sampled component does not
supply spatial housing reactions, moving-carrier corrections, brake-placement
transport, shaft elasticity or tire dynamics. Differential capacity uses sampled
commanded carrier torque without solving its within-step inertial feedback.
A caller must supply these paths where required and must not integrate the same
wheel inertia twice. Backward Euler adds numerical damping. This component is
not selected by any existing vehicle default and has no real-time qualification.

## Checks

```sh
omc Tools/msl_setup.mos
python -m pytest Tests/test_reduced_driveline.py Tests/test_differential_architectures.py
```

Tests cover open, clutch-LSD, torque-biasing and locked adapters, 1200 varied
momentum/energy/friction states, comparison with continuous rigid axles, and
mounted shaft reactions with rotor effects enabled and disabled. A specific
breakaway test explicitly uses slidingFrictionRatio=0.85. The library default
is unchanged. Broader transient vehicle and road correlation remain necessary
before selecting a sampled driveline in a qualified vehicle representation.
