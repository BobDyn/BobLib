"""Native OpenModelica DAE residual API, for fixed-mode operating-point research.

One instance per process; use separate processes for independent workers.
Event iteration is explicit. Converged residuals alone do not validate a trim.
"""
from __future__ import annotations

import ctypes as ct
import hashlib
import json
import sys
import threading
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.sparse import csc_matrix, diags
from scipy.sparse.linalg import splu


class System:
    def __init__(self, directory, *, overrides=None):
        if getattr(sys, '_boblib_native_dae_loaded', False):
            raise RuntimeError('Native DAE runtime requires a fresh process per instance')
        directory = Path(directory).resolve()
        self.metadata = json.loads((directory / 'system.json').read_text())
        for name, digest in self.metadata['sha256'].items():
            if hashlib.sha256((directory / '_build' / name).read_bytes()).hexdigest() != digest:
                raise ValueError(f'Exported artifact has changed: {name}')
        self._thread = threading.get_ident()
        self._lib = lib = ct.CDLL(str(directory / '_build' / self.metadata.get('library', 'bridge.so')))
        sys._boblib_native_dae_loaded = True
        array = np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags='C_CONTIGUOUS')
        integer = np.ctypeslib.ndpointer(dtype=np.int32, ndim=1, flags='C_CONTIGUOUS')
        lib.bob_init.argtypes = [ct.c_int, ct.POINTER(ct.c_char_p)]
        lib.bob_name.argtypes = [ct.c_int]
        lib.bob_name.restype = ct.c_char_p
        lib.bob_input_name.argtypes = [ct.c_int]
        lib.bob_input_name.restype = ct.c_char_p
        lib.bob_find.argtypes = [ct.c_char_p, ct.c_int]
        lib.bob_read.argtypes = [ct.c_int, ct.c_int]
        lib.bob_read.restype = ct.c_double
        lib.bob_initial.argtypes = [array, array, array]
        lib.bob_res.argtypes = [ct.c_double, array, array, array, array, array]
        lib.bob_pattern.argtypes = [integer, integer, integer]
        lib.bob_update_mode.argtypes = [array]
        lib.bob_mode_signature.restype = ct.c_uint64
        args = ['model', '-lv=-LOG_STDOUT', f'-f={directory}/_build/model_init.xml',
                f'-inputPath={directory}/_build']
        if overrides:
            if any(not np.isfinite(v) for v in overrides.values()):
                raise ValueError('Overrides must be finite numeric values')
            args.append('-override=' + ','.join(f'{k}={float(v):.17g}' for k, v in overrides.items()))
        argv = (ct.c_char_p * len(args))(*(s.encode() for s in args))
        if lib.bob_init(len(args), argv):
            raise RuntimeError('Native DAE initialization failed; see compiler/runtime diagnostics')
        self.nx, self.nz, self.nr, self.nu = (getattr(lib, 'bob_' + k)() for k in ('nx', 'nz', 'nr', 'nu'))
        if self.nx + self.nz != self.nr:
            raise ValueError('Expected a square index-reduced DAE')
        names = tuple(lib.bob_name(i).decode() for i in range(self.nr))
        self.state_names, self.algebraic_names = names[:self.nx], names[self.nx:]
        self.input_names = tuple(lib.bob_input_name(i).decode() for i in range(self.nu))
        self._variables = {v.get('name'): v.attrib for v in
                           ET.parse(directory / '_build/model_init.xml').findall('.//ScalarVariable')}
        self._read_cache = {}
        self.initial_state = np.empty(self.nx)
        self.initial_derivative = np.empty(self.nx)
        self.initial_algebraic = np.empty(self.nz)
        lib.bob_initial(self.initial_state, self.initial_derivative, self.initial_algebraic)
        nnz = lib.bob_nnz()
        if not nnz:
            raise RuntimeError('Compiler did not generate a DAE sparsity pattern')
        self.indptr = np.empty(self.nr + 1, dtype=np.int32)
        self.indices = np.empty(nnz, dtype=np.int32)
        self.colors = np.empty(self.nr, dtype=np.int32)
        lib.bob_pattern(self.indptr, self.indices, self.colors)
        if self.indptr[0] != 0 or self.indptr[-1] != nnz or np.any(np.diff(self.indptr) < 0):
            raise ValueError('Invalid compiler CSC pattern')
        if np.any(self.indices < 0) or np.any(self.indices >= self.nr) or np.any(self.colors < 1):
            raise ValueError('Invalid compiler sparsity indices or colors')
        for color in np.unique(self.colors):
            columns = np.flatnonzero(self.colors == color)
            rows = np.concatenate([self.indices[self.indptr[c]:self.indptr[c + 1]] for c in columns])
            if len(np.unique(rows)) != len(rows):
                raise ValueError('Compiler coloring has overlapping residual rows')
        self._jacobian_plans = {}

    def _jacobian_plan(self, algebraic_only):
        """Cache conflict-free perturbations and vectorized CSC scatter indices."""
        if algebraic_only in self._jacobian_plans:
            return self._jacobian_plans[algebraic_only]
        start = self.nx if algebraic_only else 0
        offset = self.indptr[start]
        ptr = self.indptr[start:] - offset
        rows = self.indices[offset:]
        count = self.nr - start
        colors = self.colors[start:]
        if algebraic_only:
            # Recolor the requested submatrix, using only compiler-declared
            # dependencies. Removing state columns can remove color conflicts.
            pattern = csc_matrix((np.ones(len(rows), dtype=bool), rows, ptr),
                                 shape=(self.nr, count))
            graph = (pattern.T @ pattern).tocsr()
            colors = np.full(count, -1, dtype=int)
            for col in np.argsort(-np.diff(graph.indptr), kind='stable'):
                used = set(colors[graph.indices[graph.indptr[col]:graph.indptr[col + 1]]])
                color = 0
                while color in used:
                    color += 1
                colors[col] = color
        entry_columns = np.repeat(np.arange(count), np.diff(ptr))
        groups = []
        for color in np.unique(colors):
            columns = np.flatnonzero(colors == color) + start
            entries = np.flatnonzero(colors[entry_columns] == color)
            if len(np.unique(rows[entries])) != len(entries):
                raise ValueError('Jacobian coloring has overlapping residual rows')
            groups.append((columns, columns[columns < self.nx], entries,
                           rows[entries], entry_columns[entries] + start))
        plan = ptr, rows, count, groups
        self._jacobian_plans[algebraic_only] = plan
        return plan

    def frozen_checkpoint(self):
        """Copy this instance's frozen residual arrays; not an integrator checkpoint."""
        if threading.get_ident() != self._thread:
            raise RuntimeError('Use the native DAE instance only on its owning thread')
        self._lib.bob_frozen_size.restype = ct.c_size_t
        self._lib.bob_frozen_copy.argtypes = [ct.c_void_p, ct.c_int]
        buffer = ct.create_string_buffer(self._lib.bob_frozen_size())
        self._lib.bob_frozen_copy(buffer, 0)
        return self, buffer.raw

    def restore_frozen(self, checkpoint):
        """Restore frozen arrays; call residual before reading outputs or modes."""
        if threading.get_ident() != self._thread:
            raise RuntimeError('Use the native DAE instance only on its owning thread')
        owner, data = checkpoint
        if owner is not self or len(data) != self._lib.bob_frozen_size():
            raise ValueError('Checkpoint belongs to another native instance')
        self._lib.bob_frozen_copy(ct.create_string_buffer(data), 1)

    def read(self, names):
        """Read outputs from the most recent residual evaluation (no solve)."""
        if threading.get_ident() != self._thread:
            raise RuntimeError('Use the native DAE instance only on its owning thread')
        result = {}
        for original in names:
            if original not in self._read_cache:
                name, sign, visited = original, 1, set()
                while self._variables[name].get('alias', 'noAlias') != 'noAlias':
                    if name in visited:
                        raise ValueError('Cyclic exported variable aliases')
                    visited.add(name)
                    item = self._variables[name]
                    sign *= -1 if item['alias'] == 'negatedAlias' else 1
                    name = item['aliasVariable']
                kind = {'rSta': 0, 'rDer': 0, 'rAlg': 0, 'rPar': 1, 'bAlg': 2, 'iAlg': 3}.get(
                    self._variables[name]['classType'])
                if kind is None:
                    raise ValueError(f'Unsupported native variable type: {name}')
                index = self._lib.bob_find(name.encode(), kind)
                if index < 0:
                    raise KeyError(name)
                self._read_cache[original] = index, kind, sign
            index, kind, sign = self._read_cache[original]
            value = self._lib.bob_read(index, kind)
            result[original] = 1-value if kind == 2 and sign < 0 else sign*value
        return result

    def mode_signature(self):
        """Fingerprint current discrete integers, Booleans, relations and pre-values."""
        if threading.get_ident() != self._thread:
            raise RuntimeError('Use the native DAE instance only on its owning thread')
        return f'{self._lib.bob_mode_signature():016x}'

    def update_mode(self, t, x, xdot, z, inputs=None):
        """Explicit native event iteration; return any reset continuous states.

        This changes the frozen mode for future trials. Re-solve the continuous
        equations afterward and check mode/physical admissibility separately.
        It is not a time integrator or an event-localization implementation.
        """
        self.residual(t, x, xdot, z, inputs)
        states = np.empty(self.nx)
        if self._lib.bob_update_mode(states):
            raise RuntimeError('Native DAE event iteration failed')
        return states

    def residual(self, t, x, xdot, z, inputs=None):
        """Evaluate F(t,x,xdot,z,u) without solving for z or advancing time."""
        if threading.get_ident() != self._thread:
            raise RuntimeError('Use the native DAE instance only on its owning thread')
        if not np.isfinite(t):
            raise ValueError('Time must be finite')
        if inputs is None:
            inputs = np.zeros(self.nu)
        values = []
        for name, value, size in zip(('x', 'xdot', 'z', 'inputs'), (x, xdot, z, inputs),
                                     (self.nx, self.nx, self.nz, self.nu), strict=True):
            a = np.ascontiguousarray(value, dtype=np.float64)
            if a.shape != (size,) or not np.isfinite(a).all():
                raise ValueError(f'{name} must contain {size} finite values')
            values.append(a)
        result = np.empty(self.nr)
        if self._lib.bob_res(float(t), *values, result) or not np.isfinite(result).all():
            raise RuntimeError('Native DAE residual evaluation failed')
        return result

    def jacobian(self, t, x, xdot, z, inputs=None, *, state_factor=1.0, derivative_factor=0.0,
                 algebraic_only=False):
        """Colored numerical [state_factor*F_x + derivative_factor*F_xdot, F_z].

        Uses compiler sparsity and coloring, not a dense outer FMU Jacobian.
        derivative_factor=1/h supplies the backward-Euler Newton matrix.
        algebraic_only returns F_z without perturbing the state/derivative block.
        """
        if not np.isfinite([state_factor, derivative_factor]).all():
            raise ValueError('Jacobian factors must be finite')
        y = np.r_[x, z].astype(float)
        dx = np.asarray(xdot, dtype=float)
        base = getattr(self, "prepare_trials", self.residual)(t, x, dx, z, inputs)
        evaluate_trial = getattr(self, "trial_residual", self.residual)
        steps = np.sqrt(np.finfo(float).eps) * np.maximum(1.0, np.abs(y))
        ptr, rows, count, groups = self._jacobian_plan(algebraic_only)
        values = np.empty(len(rows))
        for columns, states, entries, residual_rows, entry_columns in groups:
            trial, trial_dx = y.copy(), dx.copy()
            trial[columns] += steps[columns]
            trial[states] = y[states] + state_factor * steps[states]
            trial_dx[states] += derivative_factor * steps[states]
            delta = evaluate_trial(t, trial[:self.nx], trial_dx, trial[self.nx:], inputs) - base
            values[entries] = delta[residual_rows] / steps[entry_columns]
        return csc_matrix((values, rows, ptr), shape=(self.nr, count))

    def algebraic_jacobian(self, t, x, xdot, z, inputs=None):
        """Return the compiler-sparse F_z block with its own cached coloring."""
        return self.jacobian(t, x, xdot, z, inputs, algebraic_only=True)

    def solve_consistent(self, t=0.0, *, x=None, xdot=None, z=None, inputs=None,
                         tolerance=1e-7, max_iterations=20):
        """Solve for xdot and z at fixed x and initialized discrete mode.

        This is an explicit consistency solve, not steady-state acceptance.
        It leaves the supplied state fixed and may converge to either algebraic
        branch depending on the initial guess. Mode validity must be checked by
        the caller before interpreting an operating point physically.
        """
        if not np.isfinite(tolerance) or tolerance <= 0 or max_iterations < 1:
            raise ValueError('Use positive tolerance and iteration limit')
        x = np.array(self.initial_state if x is None else x, dtype=float, copy=True)
        dx = np.array(self.initial_derivative if xdot is None else xdot, dtype=float, copy=True)
        z = np.array(self.initial_algebraic if z is None else z, dtype=float, copy=True)
        started = time.perf_counter()
        for iteration in range(max_iterations + 1):
            r = self.residual(t, x, dx, z, inputs)
            if np.max(np.abs(r)) <= tolerance:
                return {'x': x, 'xdot': dx, 'z': z, 'residual_max': float(np.max(np.abs(r))),
                        'iterations': iteration, 'wall_s': time.perf_counter() - started}
            if iteration == max_iterations:
                break
            j = self.jacobian(t, x, dx, z, inputs, state_factor=0, derivative_factor=1)
            scale = 1 / np.maximum(1, abs(j).max(axis=1).toarray().ravel())
            step = splu((diags(scale) @ j).tocsc()).solve(-scale * r)
            merit = np.linalg.norm(scale * r)
            for alpha in (1, .5, .25, .125, .0625, .03125, .015625):
                trial_dx, trial_z = dx + alpha * step[:self.nx], z + alpha * step[self.nx:]
                try:
                    trial = self.residual(t, x, trial_dx, trial_z, inputs)
                except RuntimeError:
                    continue
                if np.max(np.abs(trial)) <= tolerance or np.linalg.norm(scale * trial) < merit:
                    dx, z = trial_dx, trial_z
                    break
            else:
                raise RuntimeError('DAE consistency line search did not improve the residual')
        raise RuntimeError(f'DAE consistency solve did not converge in {max_iterations} corrections')
