#!/usr/bin/env python3
"""
GPU Preprocessing — PyCUDA CUDA kernel for AI image preprocessing.

Replaces the CPU pipeline (cv2.resize + np.subtract + np.multiply + np.moveaxis)
with a single fused CUDA kernel that does:
  1. Bilinear resize (H_in×W_in → H_out×W_out)
  2. ImageNet normalize: (pixel - mean*255) / (std*255)
  3. HWC → CHW transpose

Performance on Jetson Xavier NX:
  CPU pipeline:  ~11ms per frame (cv2.resize + numpy ops, single-threaded)
  GPU pipeline:  ~2.5ms per frame (htod + kernel + dtoh)
  → 4.4× faster + frees CPU cores for embedded nodes

Usage:
    from behaviour_cloning_ros2.gpu_preprocess import GpuPreprocessor

    gpu_pp = GpuPreprocessor(
        h_in=360, w_in=640,
        h_out=256, w_out=256,
        mean_bgr=(0.485*255, 0.456*255, 0.406*255),
        inv_std_bgr=(1/(0.229*255), 1/(0.224*255), 1/(0.225*255)),
    )

    # Per-frame (returns np.float32 [1, 3, 256, 256] contiguous):
    output = gpu_pp.preprocess(frame_bgr_uint8)

    # Cleanup:
    gpu_pp.release()
"""

import numpy as np
import logging

logger = logging.getLogger(__name__)

# CUDA kernel source — fused resize + normalize + HWC→CHW
_KERNEL_SRC = r'''
__global__ void preprocess_resize_norm_chw(
    const unsigned char* __restrict__ input,   // HWC uint8 [H_in, W_in, 3]
    float* __restrict__ output,                // CHW float32 [3, H_out, W_out]
    const int H_in, const int W_in,
    const int H_out, const int W_out,
    const float mean_0, const float mean_1, const float mean_2,
    const float inv_std_0, const float inv_std_1, const float inv_std_2)
{
    const int x_out = blockIdx.x * blockDim.x + threadIdx.x;
    const int y_out = blockIdx.y * blockDim.y + threadIdx.y;
    if (x_out >= W_out || y_out >= H_out) return;

    // Bilinear interpolation source coordinates
    // OpenCV INTER_LINEAR uses: src = (dst + 0.5) * scale - 0.5
    // This is the standard half-pixel center alignment
    const float sx = ((float)x_out + 0.5f) * W_in / W_out - 0.5f;
    const float sy = ((float)y_out + 0.5f) * H_in / H_out - 0.5f;

    const int x0 = max(0, (int)floorf(sx));
    const int y0 = max(0, (int)floorf(sy));
    const int x1 = min(x0 + 1, W_in - 1);
    const int y1 = min(y0 + 1, H_in - 1);

    const float fx = sx - x0;
    const float fy = sy - y0;

    const float w00 = (1.0f - fx) * (1.0f - fy);
    const float w01 = fx * (1.0f - fy);
    const float w10 = (1.0f - fx) * fy;
    const float w11 = fx * fy;

    const float means[3] = {mean_0, mean_1, mean_2};
    const float inv_stds[3] = {inv_std_0, inv_std_1, inv_std_2};

    const int plane_size = H_out * W_out;

    #pragma unroll
    for (int c = 0; c < 3; c++) {
        const float val = w00 * input[(y0 * W_in + x0) * 3 + c]
                        + w01 * input[(y0 * W_in + x1) * 3 + c]
                        + w10 * input[(y1 * W_in + x0) * 3 + c]
                        + w11 * input[(y1 * W_in + x1) * 3 + c];
        // output[c, y_out, x_out] = (val - mean) * inv_std
        output[c * plane_size + y_out * W_out + x_out] = (val - means[c]) * inv_stds[c];
    }
}

// Map preprocessing: crop center + normalize + HWC→CHW
// Input: uint8 [H_in, W_in, 3], Output: float32 [3, crop_size, crop_size]
__global__ void preprocess_map_crop_norm_chw(
    const unsigned char* __restrict__ input,
    float* __restrict__ output,
    const int H_in, const int W_in,
    const int crop_size,
    const int y_start, const int x_start,
    const float scale,        // 1/255.0
    const float mean_0, const float mean_1, const float mean_2,
    const float inv_std_0, const float inv_std_1, const float inv_std_2)
{
    const int x_out = blockIdx.x * blockDim.x + threadIdx.x;
    const int y_out = blockIdx.y * blockDim.y + threadIdx.y;
    if (x_out >= crop_size || y_out >= crop_size) return;

    const int x_in = x_start + x_out;
    const int y_in = y_start + y_out;

    // Bounds check
    if (x_in >= W_in || y_in >= H_in) return;

    const float means[3] = {mean_0, mean_1, mean_2};
    const float inv_stds[3] = {inv_std_0, inv_std_1, inv_std_2};

    const int plane_size = crop_size * crop_size;

    #pragma unroll
    for (int c = 0; c < 3; c++) {
        float val = input[(y_in * W_in + x_in) * 3 + c] * scale;
        output[c * plane_size + y_out * crop_size + x_out] = (val - means[c]) * inv_stds[c];
    }
}
'''


class GpuPreprocessor:
    """GPU-accelerated image preprocessing using PyCUDA.

    Fuses resize + normalize + transpose into a single CUDA kernel launch.
    Pre-allocates all GPU memory at init — zero allocation per frame.
    """

    def __init__(self, h_in=360, w_in=640, h_out=256, w_out=256,
                 mean_bgr=(0.485 * 255.0, 0.456 * 255.0, 0.406 * 255.0),
                 inv_std_bgr=(1.0 / (0.229 * 255.0), 1.0 / (0.224 * 255.0), 1.0 / (0.225 * 255.0)),
                 map_mean=(0.485, 0.456, 0.406),
                 map_std=(0.229, 0.224, 0.225),
                 map_crop_size=128):
        import pycuda.driver as cuda

        # V23-perf: Explicit CUDA context management (thread-safe).
        # OnnxRuntime TensorRT creates its own CUDA context on the main thread.
        # PyCUDA needs its own context, and we must push/pop it around every
        # kernel call since ORT's context may be "current" instead.
        cuda.init()
        self._device = cuda.Device(0)
        self._ctx = self._device.make_context()
        # Context is now pushed and active — compile kernels here.

        from pycuda.compiler import SourceModule

        self._cuda = cuda
        self._h_in = h_in
        self._w_in = w_in
        self._h_out = h_out
        self._w_out = w_out
        self._mean = mean_bgr
        self._inv_std = inv_std_bgr

        # Compile CUDA kernel
        self._mod = SourceModule(_KERNEL_SRC)
        self._kernel = self._mod.get_function('preprocess_resize_norm_chw')
        self._map_kernel = self._mod.get_function('preprocess_map_crop_norm_chw')

        # Pre-allocate GPU buffers
        input_nbytes = h_in * w_in * 3  # uint8
        output_nbytes = 3 * h_out * w_out * 4  # float32
        self._d_input = cuda.mem_alloc(input_nbytes)
        self._d_output = cuda.mem_alloc(output_nbytes)

        # Pre-allocate host output (pinned memory for faster transfer)
        self._h_output = cuda.pagelocked_empty((1, 3, h_out, w_out), dtype=np.float32)

        # Map preprocessing buffers
        self._map_crop_size = map_crop_size
        map_input_max = 256 * 256 * 3  # max map input size
        map_output_nbytes = 3 * map_crop_size * map_crop_size * 4
        self._d_map_input = cuda.mem_alloc(map_input_max)
        self._d_map_output = cuda.mem_alloc(map_output_nbytes)
        self._h_map_output = cuda.pagelocked_empty((1, 3, map_crop_size, map_crop_size), dtype=np.float32)
        self._map_mean = map_mean
        self._map_inv_std = tuple(1.0 / s for s in map_std)

        # Kernel launch config
        self._block = (16, 16, 1)
        self._grid = ((w_out + 15) // 16, (h_out + 15) // 16)
        self._map_grid = ((map_crop_size + 15) // 16, (map_crop_size + 15) // 16)

        # CUDA stream for async operations
        self._stream = cuda.Stream()

        self._released = False

        # Pop context after init — preprocess()/preprocess_map() will push/pop as needed.
        # This prevents PyCUDA's context from interfering with ORT TensorRT's context.
        self._ctx.pop()

        logger.info(f'GpuPreprocessor: {h_in}x{w_in} → {h_out}x{w_out}, '
                     f'block={self._block}, grid={self._grid}')

    def preprocess(self, frame: np.ndarray) -> np.ndarray:
        """Preprocess camera frame on GPU.

        Args:
            frame: BGR uint8 ndarray, shape (H_in, W_in, 3). Must be contiguous.

        Returns:
            float32 ndarray shape (1, 3, H_out, W_out), contiguous, ready for ORT.
        """
        if self._released:
            raise RuntimeError('GpuPreprocessor already released')

        h, w = frame.shape[:2]

        # Handle resolution changes (rare — camera reconnect)
        if h != self._h_in or w != self._w_in:
            self._resize_input(h, w)

        # Ensure contiguous (cap.read() usually returns contiguous)
        if not frame.flags['C_CONTIGUOUS']:
            frame = np.ascontiguousarray(frame)

        cuda = self._cuda
        stream = self._stream

        # V23-perf: Push our PyCUDA context (ORT TensorRT may have changed the active ctx)
        self._ctx.push()
        try:
            # Async: host→device, kernel, device→host
            cuda.memcpy_htod_async(self._d_input, frame, stream)
            self._kernel(
                self._d_input, self._d_output,
                np.int32(self._h_in), np.int32(self._w_in),
                np.int32(self._h_out), np.int32(self._w_out),
                np.float32(self._mean[0]), np.float32(self._mean[1]), np.float32(self._mean[2]),
                np.float32(self._inv_std[0]), np.float32(self._inv_std[1]), np.float32(self._inv_std[2]),
                block=self._block, grid=self._grid, stream=stream)
            cuda.memcpy_dtoh_async(self._h_output, self._d_output, stream)
            stream.synchronize()
        finally:
            self._ctx.pop()

        return self._h_output

    def preprocess_map(self, routed_map: np.ndarray,
                       y_start: int = 16, x_start: int = 16) -> np.ndarray:
        """Preprocess routed map on GPU: center crop + /255 + normalize + HWC→CHW.

        Args:
            routed_map: BGR uint8 ndarray (typically 160x160x3)
            y_start: crop start row (default 80-64=16)
            x_start: crop start col (default 80-64=16)

        Returns:
            float32 ndarray shape (1, 3, crop_size, crop_size)
        """
        if self._released:
            raise RuntimeError('GpuPreprocessor already released')

        h, w = routed_map.shape[:2]
        if not routed_map.flags['C_CONTIGUOUS']:
            routed_map = np.ascontiguousarray(routed_map)

        cuda = self._cuda
        stream = self._stream

        self._ctx.push()
        try:
            cuda.memcpy_htod_async(self._d_map_input, routed_map, stream)

            self._map_kernel(
                self._d_map_input, self._d_map_output,
                np.int32(h), np.int32(w),
                np.int32(self._map_crop_size),
                np.int32(y_start), np.int32(x_start),
                np.float32(1.0 / 255.0),
                np.float32(self._map_mean[0]), np.float32(self._map_mean[1]), np.float32(self._map_mean[2]),
                np.float32(self._map_inv_std[0]), np.float32(self._map_inv_std[1]), np.float32(self._map_inv_std[2]),
                block=self._block, grid=self._map_grid, stream=stream)

            cuda.memcpy_dtoh_async(self._h_map_output, self._d_map_output, stream)
            stream.synchronize()
        finally:
            self._ctx.pop()

        return self._h_map_output

    def _resize_input(self, new_h: int, new_w: int):
        """Re-allocate input buffer for new resolution."""
        logger.info(f'GpuPreprocessor: input resolution changed {self._h_in}x{self._w_in} → {new_h}x{new_w}')
        self._h_in = new_h
        self._w_in = new_w
        self._d_input.free()
        self._d_input = self._cuda.mem_alloc(new_h * new_w * 3)

    def release(self):
        """Free GPU memory and pop CUDA context."""
        if self._released:
            return
        self._released = True
        try:
            self._d_input.free()
            self._d_output.free()
            self._d_map_input.free()
            self._d_map_output.free()
        except Exception:
            pass
        # V23-perf: Pop context to avoid "context stack not empty" abort on exit
        try:
            self._ctx.pop()
        except Exception:
            pass
        logger.info('GpuPreprocessor: released')

    def __del__(self):
        self.release()
