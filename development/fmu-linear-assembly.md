# FMU linear assembly control

The profile in [lhre PR 369](https://github.com/LonghornRacingElectric/lhre/pull/369)
places about half the CPU in a torn linear system and its generated Jacobian.
This change makes the tearing limit explicit in the public VehicleFMI exporter.
It provides a reproducible experiment control. It is not a validated speed fix.

The existing compiler configuration remains the default. An explicit limit
sets `--maxSizeLinearTearing` and ignores model command-line annotations,
which otherwise reinstate VehicleFMI's limit of 5000. Other exporter options,
CVODE tolerances, runtime corrections, and model equations remain as configured.
The FMU records the effective compiler options in `resources/boblib-export.json`.

## Use

```sh
make modelica-fmu-export MODELICA_FMU_LINEAR_TEARING_LIMIT=0
python3 Tests/modelica_fmu_export.py --linear-tearing-limit 0 --output-dir build/direct
```

The public Python API accepts `export_fmu(..., linear_tearing_limit=0)`.
Omit the argument to retain the original configuration. Negative values are
rejected before compilation. Zero requests direct linear assembly, not a
sparse solver. The separate reusable exporter under Tools is unchanged.

## Observed tradeoff

Both builds used BobLib c3a8bf4, the default headless VehicleFMI, Docker image
`lhre-simulation:local`, OpenModelica 1.27.1, Modelica 4.1.0,
VehicleInterfaces 2.0.2, and FMPy 0.3.32 on Linux x86-64 under WSL2.
The only source change for the direct-assembly build was the compiler setting.

| Generated source metric | Default limit 5000 | Direct assembly, limit 0 |
| --- | ---: | ---: |
| Largest linear system | 19 unknowns | 1,313 unknowns |
| Linear-system C source | 18.3 MB | 12.0 MB |
| Jacobian C source | 11.2 MB | 1.51 MB |

The eight-second drive used 20 ms communication steps and relative tolerance
1e-6. It commanded 15% accelerator for six seconds, a 0.4 rad sinusoidal
handwheel input from two seconds, then 10% brake. The default completed its
400 steps at a mean 105 ms per step. The direct-assembly run did not finish
after more than four minutes and was stopped. No completed trajectory or
qualified speedup exists for that build.

The generated runtime reported that sparse solvers were unavailable and that
it fell back to a dense solver. The FMU contains neither linearSolverKlu.c
nor linearSolverUmfpack.c. Smaller generated code therefore did not produce
a faster solve. Disabling tearing should not become the default with this
runtime. Sparse linear-solver support is the next prerequisite to investigate.

A separate scalar-inlining experiment removed 648 reflection-helper calls,
but changed the full trajectory by up to 5.95 m/s and 40.4 rad/s of wheel
speed. Both versions repeated deterministically. That candidate was rejected
and its model changes are not part of this PR.

## Reproduce and validate

Use separate clean source trees in the same Linux Docker image. Build one
with the default command and the other with the explicit limit:

```sh
make modelica-fmu-export MODELICA_FMU_OUTPUT_DIR=/out/baseline MODELICA_FMU_TIMEOUT_S=1800
make modelica-fmu-export MODELICA_FMU_OUTPUT_DIR=/out/direct MODELICA_FMU_TIMEOUT_S=1800 MODELICA_FMU_LINEAR_TEARING_LIMIT=0
# Bound the experiment: direct assembly is expensive with this runtime.
timeout 180s python3 development/benchmark_fmu_linear_assembly.py \
  --baseline /out/baseline/VehicleFMI.fmu \
  --candidate /out/direct/VehicleFMI.fmu --output /out/comparison
make test-python lint modelica-lint
```

The regression exports a coupled linear system with a conflicting Modelica
annotation. It checks that direct assembly actually reaches generated C,
checks the embedded options, and integrates every unknown against its
analytical solution. The default-options test preserves the original behavior.

This study does not use the Orion calibration or the hil/Jetson hardware.
No downstream pin or FMU artifact was changed. The full vehicle regression
suite and the original closed-loop autonomy benchmark were not run.
