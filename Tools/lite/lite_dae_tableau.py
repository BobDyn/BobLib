"""Read a stiffly accurate research tableau from the installed SUNDIALS library.

The selected fifth-order ESDIRK method has one explicit initial stage and six
implicit stages with a shared diagonal. All stage times lie within the step.
The generated header stores the numerical coefficients used by each build.
"""

import ctypes as ct
import hashlib
from pathlib import Path

import numpy as np


def fifth_order():
    class Table(ct.Structure):
        _fields_ = [
            ("q", ct.c_int),
            ("p", ct.c_int),
            ("stages", ct.c_int),
            ("A", ct.POINTER(ct.POINTER(ct.c_double))),
            ("c", ct.POINTER(ct.c_double)),
            ("b", ct.POINTER(ct.c_double)),
            ("d", ct.POINTER(ct.c_double)),
        ]

    path = Path("/usr/lib/libsundials_arkode.so").resolve()
    library = ct.CDLL(str(path))
    load = library.ARKodeButcherTable_LoadDIRKByName
    load.argtypes = [ct.c_char_p]
    load.restype = ct.POINTER(Table)
    library.ARKodeButcherTable_Free.argtypes = [ct.POINTER(Table)]
    name = "ARKODE_ESDIRK547L2SA2_7_4_5"
    pointer = load(name.encode())
    if not pointer:
        raise ValueError("Installed SUNDIALS lacks " + name)
    try:
        table = pointer.contents
        a = np.array([[table.A[i][j] for j in range(table.stages)] for i in range(table.stages)])
        nodes = np.array([table.c[i] for i in range(table.stages)])
        weights = np.array([table.b[i] for i in range(table.stages)])
        embedded = np.array([table.d[i] for i in range(table.stages)])
        if (
            table.q != 5
            or table.stages != 7
            or np.any(np.triu(a, 1))
            or np.any(a[0])
            or not np.all(a.diagonal()[1:] == a[1, 1])
            or not np.allclose(a[-1], weights, atol=1e-14, rtol=0)
            or not np.allclose(a.sum(axis=1), nodes, atol=1e-14, rtol=0)
            or np.any(nodes < 0)
            or np.any(nodes > 1)
        ):
            raise ValueError("Unsupported ESDIRK structure")
        if table.p != 4 or not np.isclose(embedded.sum(), 1):
            raise ValueError("Unsupported embedded ESDIRK formula")
        return (
            a[1, 1],
            a.tolist(),
            dict(
                name=name,
                library=str(path),
                embedded_weights=embedded.tolist(),
                library_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            ),
        )
    finally:
        library.ARKodeButcherTable_Free(pointer)
