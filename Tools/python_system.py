"""Portable Python runtime copied into generated BobLib equation bundles.

The callable residual is xdot - f(t, x, u) after Modelica index reduction.
Algebraic constraints are solved by the FMU; raw DAE equations are in equations.xml.
Residual evaluations hold the initialized discrete mode fixed. Use simulate() for
integration with event handling, not an unguarded solve_ivp(rhs) call.
"""
from __future__ import annotations

import hashlib
import json
import shutil
from ctypes import POINTER, c_double
from pathlib import Path

import numpy as np
from fmpy import extract, instantiate_fmu, read_model_description, simulate_fmu
from fmpy.simulation import (
    apply_start_values,
    settable_in_initialization_mode,
    settable_in_instantiated,
)


class System:
    """Load compiled equations and their metadata without a Modelica installation."""

    def __init__(self, directory):
        self.directory = Path(directory).resolve()
        self.metadata = json.loads((self.directory / 'system.json').read_text())
        for name, digest in self.metadata['files'].items():
            path = self.directory / name
            if path.parent != self.directory or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
                raise ValueError(f'Missing or modified system artifact: {name}')
        self.archive = self.directory / 'model.fmu'
        self.description = read_model_description(str(self.archive))
        if self.description.fmiVersion != '2.0' or self.description.modelExchange is None:
            raise ValueError('System requires FMI 2.0 Model Exchange')
        self.variables = {v.name: v for v in self.description.modelVariables}
        self.state_names = tuple(d.variable.derivative.name for d in self.description.derivatives)
        self.input_names = tuple(v.name for v in self.description.modelVariables if v.causality == 'input')
        self._fmu = None
        self._unpacked = None

    def _start_values(self, values):
        values = dict(values or {})
        for name in values:
            variable = self.variables.get(name)
            if variable is None or not (
                settable_in_instantiated(variable) or settable_in_initialization_mode(variable)
            ):
                raise ValueError(f'Unknown or non-settable initial value: {name}')
        return values

    def initialize(self, *, start_time=0., start_values=None, tolerance=1e-6):
        """Initialize a new consistent state; use the returned object as a context manager.

        Parameters
        ----------
        start_time : float
            Initial simulation time in seconds.
        start_values : dict, optional
            FMI-settable parameters, inputs and initial states by Modelica name.
        tolerance : float
            Relative tolerance supplied to FMI initialization.
        """
        if self._fmu is not None:
            raise RuntimeError('Close the existing session before initializing again')
        values = self._start_values(start_values)
        try:
            self._unpacked = extract(str(self.archive))
            self._fmu = instantiate_fmu(self._unpacked, self.description, fmi_type='ModelExchange')
            fmu = self._fmu
            fmu.setupExperiment(startTime=start_time, tolerance=tolerance)
            values = apply_start_values(fmu, self.description, values, settable=settable_in_instantiated)
            fmu.enterInitializationMode()
            values = apply_start_values(fmu, self.description, values, settable=settable_in_initialization_mode)
            if values:
                raise ValueError(f'Initial values were not applied: {sorted(values)}')
            fmu.exitInitializationMode()
            for _ in range(100):
                more, terminate, _, _, scheduled, event_time = fmu.newDiscreteStates()
                if terminate:
                    raise RuntimeError('Model requested termination during initialization')
                if not more:
                    break
            else:
                raise RuntimeError('Initial event iteration did not converge')
            self.next_event_time = event_time if scheduled else None
            fmu.enterContinuousTimeMode()
            self.initial_time = float(start_time)
            self.initial_state = self._get_vector(fmu.getContinuousStates, len(self.state_names))
            self.state_nominals = self._get_vector(fmu.getNominalsOfContinuousStates, len(self.state_names))
            return self
        except BaseException:
            self.close()
            raise

    @staticmethod
    def _get_vector(function, size):
        values = np.empty(size, dtype=np.float64)
        function(values.ctypes.data_as(POINTER(c_double)), size)
        return values

    def _vector(self, values):
        vector = np.ascontiguousarray(values, dtype=np.float64)
        if vector.shape != (len(self.state_names),) or not np.all(np.isfinite(vector)):
            raise ValueError(f'Expected {len(self.state_names)} finite state values')
        return vector

    def _set_point(self, time, state, inputs):
        if self._fmu is None:
            raise RuntimeError('Call initialize() before evaluating equations')
        if not np.isfinite(time):
            raise ValueError('Time must be finite')
        vector = self._vector(state)
        inputs = dict(inputs or {})
        for name, value in inputs.items():
            variable = self.variables.get(name)
            if (variable is None or variable.causality != 'input' or variable.type != 'Real'
                    or variable.variability != 'continuous'):
                raise ValueError(f'Not a continuous Real input: {name}')
            if not np.isfinite(value):
                raise ValueError(f'Input must be finite: {name}')
        self._fmu.setTime(float(time))
        self._fmu.setContinuousStates(vector.ctypes.data_as(POINTER(c_double)), len(vector))
        if inputs:
            self._fmu.setReal([self.variables[n].valueReference for n in inputs], list(inputs.values()))

    def rhs(self, time, state, inputs=None):
        """Evaluate state derivatives in the initialized discrete mode.

        This does not advance time, localize events, or switch friction modes.
        Omitted inputs retain their previous values in this session.
        """
        self._set_point(time, state, inputs)
        return self._get_vector(self._fmu.getDerivatives, len(self.state_names))

    def residual(self, time, state, derivative, inputs=None):
        """Evaluate xdot - f(t,x,u); derivative targets need not be zero."""
        return self._vector(derivative) - self.rhs(time, state, inputs)

    def event_indicators(self, time, state, inputs=None):
        """Return switching surfaces; crossing one invalidates a fixed-mode trim search."""
        self.rhs(time, state, inputs)
        return self._get_vector(self._fmu.getEventIndicators, self.description.numberOfEventIndicators)

    def read(self, names):
        """Read named Real variables at the last evaluated point, including algebraic outputs."""
        if self._fmu is None:
            raise RuntimeError('Call initialize() before reading variables')
        names = list(names)
        if any(n not in self.variables or self.variables[n].type != 'Real' for n in names):
            raise ValueError('read() requires known Real variable names')
        return dict(zip(names, self._fmu.getReal([self.variables[n].valueReference for n in names]), strict=True))

    def simulate(self, stop_time, *, start_time=0., start_values=None, inputs=None,
                 outputs=None, output_interval=None, tolerance=1e-6):
        """Simulate a fresh instance using FMPy's Model Exchange integrator and event handling.

        Parameters
        ----------
        inputs : numpy.ndarray, optional
            Structured array with a time column and named FMI input columns.
        outputs : list[str], optional
            Variables to record. Defaults to states and public outputs.
        """
        if self._fmu is not None:
            raise RuntimeError('Close the residual session before starting a fresh simulation')
        if not np.isfinite(stop_time) or stop_time <= start_time:
            raise ValueError('stop_time must be finite and greater than start_time')
        if outputs is None:
            outputs = list(dict.fromkeys([*self.state_names, *(
                v.name for v in self.description.modelVariables if v.causality == 'output')]))
        unknown = set(outputs) - self.variables.keys()
        if unknown:
            raise ValueError(f'Unknown outputs: {sorted(unknown)}')
        values = self._start_values(start_values)
        unpacked = extract(str(self.archive))
        instance = None
        try:
            instance = instantiate_fmu(unpacked, self.description, fmi_type='ModelExchange')
            update = instance.newDiscreteStates

            def update_and_restart():
                # A discontinuous input can change derivatives without changing
                # states. Conservatively restart external integration at every
                # event boundary instead of retaining stale multistep history.
                info = list(update())
                info[3] = True
                return tuple(info)

            instance.newDiscreteStates = update_and_restart
            return simulate_fmu(unpacked, model_description=self.description, fmu_instance=instance,
                                fmi_type='ModelExchange', solver='CVode',
                                start_time=start_time, stop_time=stop_time,
                                start_values=values, input=inputs, output=outputs,
                                output_interval=output_interval, relative_tolerance=tolerance)
        finally:
            if instance is not None:
                instance.freeInstance()
            shutil.rmtree(unpacked)

    def close(self):
        """Release the native instance and temporary extraction directory."""
        try:
            if self._fmu is not None:
                self._fmu.freeInstance()
        finally:
            self._fmu = None
            if self._unpacked is not None:
                shutil.rmtree(self._unpacked)
                self._unpacked = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
