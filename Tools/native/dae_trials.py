"""Opt-in dependency-limited Jacobian trials; experimental native ABI."""
import ctypes as ct
import json
import threading
from collections import defaultdict
from pathlib import Path

import numpy as np


class DependencyTrials:
    """Mixin over System. Full calls invalidate the cached trial baseline."""

    def __init__(self, directory, **kwargs):
        super().__init__(directory, **kwargs)
        nodes = json.loads((Path(directory) / '_build/dae_dependencies.json').read_text())
        self._trial_users = defaultdict(set)
        self._trial_defines = []
        self._trial_always = set()
        for i, node in enumerate(nodes):
            for name in node['uses']:
                self._trial_users[name].add(i)
            self._trial_defines.append(node['defines'])
            if node['always']:
                self._trial_always.add(i)
        self._trial_plans = {}
        self._trial_base = None
        lib = self._lib
        array = np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags='C_CONTIGUOUS')
        integer = np.ctypeslib.ndpointer(dtype=np.int32, ndim=1, flags='C_CONTIGUOUS')
        lib.bob_trial.argtypes = [ct.c_double, array, array, array, array, integer, ct.c_int, array]
        lib.bob_derivative_name.argtypes = [ct.c_int]
        lib.bob_derivative_name.restype = ct.c_char_p
        self._trial_names = np.array(self.state_names + tuple(
            lib.bob_derivative_name(i).decode() for i in range(self.nx))
            + self.algebraic_names + self.input_names, dtype=object)

    def residual(self, *args, **kwargs):
        self._trial_base = None
        return super().residual(*args, **kwargs)

    def restore_frozen(self, *args, **kwargs):
        self._trial_base = None
        return super().restore_frozen(*args, **kwargs)

    def prepare_trials(self, t, x, xdot, z, inputs=None):
        if inputs is None:
            inputs = np.zeros(self.nu)
        result = self.residual(t, x, xdot, z, inputs)
        if self._lib.bob_prepare_trials():
            raise RuntimeError('Failed to prepare dependency trials')
        self._trial_time = t
        self._trial_base = np.concatenate((x, xdot, z, inputs))
        return result

    def trial_residual(self, t, x, xdot, z, inputs=None):
        if threading.get_ident() != self._thread:
            raise RuntimeError('Use the native DAE instance only on its owning thread')
        if self._trial_base is None or t != self._trial_time:
            raise RuntimeError('Dependency trials require a current baseline at the same time')
        if inputs is None:
            inputs = np.zeros(self.nu)
        arrays = [np.ascontiguousarray(a, dtype=float) for a in (x, xdot, z, inputs)]
        if any(a.shape != (n,) or not np.isfinite(a).all()
               for a, n in zip(arrays, (self.nx, self.nx, self.nz, self.nu), strict=True)):
            raise ValueError('Invalid dependency trial vectors')
        changed = tuple(np.flatnonzero(np.concatenate(arrays) != self._trial_base))
        if changed not in self._trial_plans:
            dirty = set(self._trial_always)
            pending = [str(self._trial_names[i]) for i in changed]
            pending += [v for i in dirty for v in self._trial_defines[i]]
            visited = set()
            while pending:
                name = pending.pop()
                if name in visited:
                    continue
                visited.add(name)
                for node in self._trial_users[name] - dirty:
                    dirty.add(node)
                    pending.extend(self._trial_defines[node])
            self._trial_plans[changed] = np.array(sorted(dirty), dtype=np.int32)
        indices = self._trial_plans[changed]
        result = np.empty(self.nr)
        if self._lib.bob_trial(t, *arrays, indices, len(indices), result) or not np.isfinite(result).all():
            raise RuntimeError('Dependency trial residual failed')
        return result
