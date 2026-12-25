# Corner headers of the LiteDirect build

The LiteDirect build rewrites these two headers as text, for example to replace
the exact corner geometry with interpolated tables
(`development/prototypes/interpolate_corner_geometry.py`). It needs the exact
source its rewrites were written for, so it keeps its own copies.

BobLib itself uses `BobLib/Resources/Include`. Change the geometry there. Delete
this folder together with the LiteDirect build.
