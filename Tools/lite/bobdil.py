"""Channel ordering and NumPy bindings for a driver-controlled Lite FMU."""

import ctypes as ct

import numpy as np

from .lite_dae_outputs import DIL, RAW_NAMES, REACTIONS

COMMANDS = ["acceleratorPedalCommand", "brakePedalCommand", "steeringAngleCommand"]
OUTPUTS = list(dict.fromkeys(DIL + REACTIONS + list(RAW_NAMES)))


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
