// CUDA gather kernel for the 360 stitching: out[i] = faces[lut[i]]  (lut from cavus_sim._fast.build_lut, -1 = black).
// Build:  tools/build_cuda.sh   ->  cavus_sim/libcavus_cuda.so  (loaded with ctypes by cavus_sim/cuda_remap.py)
#include <cstdio>
#include <cstdint>
#include <cuda_runtime.h>

struct Ctx { int32_t *lut; uint8_t *faces, *out; size_t n_out, face_px, faces_bytes; };

__global__ void gather(const int32_t *lut, const uint8_t *faces, uint8_t *out, size_t n) {
  size_t i = blockIdx.x * (size_t)blockDim.x + threadIdx.x;
  if (i >= n) return;
  int32_t e = lut[i];
  if (e < 0) { out[3 * i] = out[3 * i + 1] = out[3 * i + 2] = 0; return; }
  const uint8_t *s = faces + 3 * (size_t)e;           // faces are stored one after the other, so the lut index is the pixel index
  out[3 * i] = s[0]; out[3 * i + 1] = s[1]; out[3 * i + 2] = s[2];
}

extern "C" {
void *cavus_cuda_create(const int32_t *lut, size_t n_out, size_t face_px) {
  Ctx *c = new Ctx{nullptr, nullptr, nullptr, n_out, face_px, 6 * face_px * 3};
  if (cudaMalloc(&c->lut, n_out * 4) || cudaMalloc(&c->faces, c->faces_bytes) || cudaMalloc(&c->out, n_out * 3)) { delete c; return nullptr; }
  cudaMemcpy(c->lut, lut, n_out * 4, cudaMemcpyHostToDevice);
  return c;
}
int cavus_cuda_remap(void *h, const uint8_t *faces6, uint8_t *out) {
  Ctx *c = static_cast<Ctx *>(h);
  if (cudaMemcpy(c->faces, faces6, c->faces_bytes, cudaMemcpyHostToDevice)) return 1;
  const int T = 256;
  gather<<<(unsigned)((c->n_out + T - 1) / T), T>>>(c->lut, c->faces, c->out, c->n_out);
  if (cudaGetLastError()) return 2;
  if (cudaMemcpy(out, c->out, c->n_out * 3, cudaMemcpyDeviceToHost)) return 3;      // also synchronises
  return 0;
}
void cavus_cuda_destroy(void *h) {
  Ctx *c = static_cast<Ctx *>(h);
  if (!c) return;
  cudaFree(c->lut); cudaFree(c->faces); cudaFree(c->out); delete c;
}
}
