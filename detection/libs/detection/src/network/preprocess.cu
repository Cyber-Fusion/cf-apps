// The detector's input on the GPU: an RGB8 picture of any size, resized
// bilinearly to the network's square input, scaled to 0..1, planar (CHW). One
// thread per output pixel.
#include "preprocess.hpp"

namespace detection::network {
namespace {

__global__ void resize_rgb_to_chw(const uint8_t *src, int sw, int sh,
                                  float *dst, int dw, int dh) {
  const int x = blockIdx.x * blockDim.x + threadIdx.x;
  const int y = blockIdx.y * blockDim.y + threadIdx.y;
  if (x >= dw || y >= dh)
    return;
  // Pixel centres aligned (half-pixel), clamped at the borders.
  const float fx = fminf(fmaxf((x + 0.5f) * sw / dw - 0.5f, 0.0f), sw - 1.0f);
  const float fy = fminf(fmaxf((y + 0.5f) * sh / dh - 0.5f, 0.0f), sh - 1.0f);
  const int x0 = static_cast<int>(fx), y0 = static_cast<int>(fy);
  const int x1 = min(x0 + 1, sw - 1), y1 = min(y0 + 1, sh - 1);
  const float ax = fx - x0, ay = fy - y0;
  const size_t plane = static_cast<size_t>(dw) * dh;
  for (int c = 0; c < 3; ++c) {
    const float p00 = src[(y0 * sw + x0) * 3 + c],
                p01 = src[(y0 * sw + x1) * 3 + c];
    const float p10 = src[(y1 * sw + x0) * 3 + c],
                p11 = src[(y1 * sw + x1) * 3 + c];
    const float top = p00 + (p01 - p00) * ax, bottom = p10 + (p11 - p10) * ax;
    dst[c * plane + static_cast<size_t>(y) * dw + x] =
        (top + (bottom - top) * ay) * (1.0f / 255.0f);
  }
}

} // namespace

cudaError_t resize_rgb_to_chw(const uint8_t *src, int sw, int sh, float *dst,
                              int dw, int dh, cudaStream_t stream) {
  const dim3 block(16, 16);
  const dim3 grid((dw + block.x - 1) / block.x, (dh + block.y - 1) / block.y);
  resize_rgb_to_chw<<<grid, block, 0, stream>>>(src, sw, sh, dst, dw, dh);
  return cudaGetLastError();
}

} // namespace detection::network
