"""Project-local exact grid traversal; no Python mesh of sampled rays."""
import ctypes
import functools
import os
import pathlib
import numpy as np

@functools.lru_cache(maxsize=1)
def _library():
    root=pathlib.Path(os.environ.get('WALKER_ROOT','/mnt/walker-slam'))
    lib=ctypes.CDLL(str(root/'build/native/libwalker_grid.so'))
    lib.walker_trace_free.argtypes=[
        np.ctypeslib.ndpointer(dtype=np.int8,ndim=2,flags=('C_CONTIGUOUS','WRITEABLE')),
        ctypes.c_int,ctypes.c_double,ctypes.c_double,ctypes.c_double,ctypes.c_double,
        np.ctypeslib.ndpointer(dtype=np.float64,ndim=2,flags='C_CONTIGUOUS'),ctypes.c_size_t]
    lib.walker_trace_free.restype=ctypes.c_int
    return lib

def trace_free(cells,origin,ends,resolution,lower):
    origin=np.asarray(origin,dtype=np.float64)
    ends=np.ascontiguousarray(ends,dtype=np.float64)
    if (not isinstance(cells,np.ndarray) or cells.dtype!=np.int8 or cells.ndim!=2 or
        cells.shape[0]!=cells.shape[1] or not cells.flags.c_contiguous or not cells.flags.writeable or
        not 1<=cells.shape[0]<=2000 or origin.shape!=(2,) or ends.ndim!=2 or ends.shape[1]!=2 or
        not np.isfinite(origin).all() or not np.isfinite(ends).all() or
        not np.isfinite(resolution) or resolution<=0 or not np.isfinite(lower)):
        raise ValueError('invalid ray traversal inputs')
    status=_library().walker_trace_free(cells,len(cells),resolution,lower,origin[0],origin[1],ends,len(ends))
    if status:raise ValueError('native grid traversal rejected inputs')
