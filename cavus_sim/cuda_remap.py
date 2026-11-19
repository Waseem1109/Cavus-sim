"""ctypes wrapper of the optional CUDA gather kernel (src/cuda/remap.cu, build with tools/build_cuda.sh)."""
import ctypes
import os

import numpy as np

_lib = ctypes.CDLL(os.path.join(os.path.dirname(__file__), "libcavus_cuda.so"))          # ImportError-like failure if not built
_lib.cavus_cuda_create.restype = ctypes.c_void_p
_lib.cavus_cuda_create.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_size_t]
_lib.cavus_cuda_remap.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p]
_lib.cavus_cuda_destroy.argtypes = [ctypes.c_void_p]


class CudaRemap:
    def __init__(self, lut, face_bytes):
        lut = np.ascontiguousarray(lut, np.int32)
        self.n_out = lut.size
        self.h = _lib.cavus_cuda_create(lut.ctypes.data, lut.size, face_bytes // 3)
        if not self.h:
            raise RuntimeError("cudaMalloc failed")

    def remap(self, faces, H, W):
        buf = np.ascontiguousarray(np.concatenate([f.reshape(-1) for f in faces]))
        out = np.empty((H, W, 3), np.uint8)
        rc = _lib.cavus_cuda_remap(self.h, buf.ctypes.data, out.ctypes.data)
        if rc:
            raise RuntimeError(f"cuda remap failed ({rc})")
        return out

    def __del__(self):
        if getattr(self, "h", None):
            _lib.cavus_cuda_destroy(self.h)
