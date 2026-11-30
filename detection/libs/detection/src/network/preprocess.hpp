#pragma once
#include <cstdint>
#include <cuda_runtime_api.h>

namespace detection::network {
// RGB8 (sw x sh, interleaved) to float CHW (dw x dh) in 0..1, bilinear;
// enqueued on `stream`.
cudaError_t resize_rgb_to_chw(const uint8_t *src, int sw, int sh, float *dst,
                              int dw, int dh, cudaStream_t stream);
} // namespace detection::network
