// Plain CUDA kernel (not OptiX): turns the float4 accumulation buffer into the rgba8 image.
// Lives in a .cu file because MSVC can't compile kernels, called from OptixRenderer::computeFinalPixelColors().

#include <cuda_runtime.h>
#include <cstdint>

namespace
{
    __device__ uint32_t toByte(float x)
    {
        x = fminf(fmaxf(x, 0.f), 1.f);
        return static_cast<uint32_t>(x * 255.f);   // same conversion as Project 2
    }

    __global__ void finalPixelColorsKernel(const float4* accum, uint32_t* out, int2 size, int numFrames)
    {
        const int x = blockIdx.x * blockDim.x + threadIdx.x;
        const int y = blockIdx.y * blockDim.y + threadIdx.y;
        if (x >= size.x || y >= size.y)
            return;

        const int i = y * size.x + x;
        const float inv = 1.f / static_cast<float>(numFrames);
        const float4 c = accum[i];

        // Bytes r, g, b, a in memory order (matches QImage::Format_RGBX8888 / uchar4)
        out[i] = toByte(c.x * inv) | (toByte(c.y * inv) << 8) | (toByte(c.z * inv) << 16) | (255u << 24);
    }
}

void launchFinalPixelColors(const float4* accum, uint32_t* out, int2 size, int numFrames, cudaStream_t stream)
{
    const dim3 block(16, 16);
    const dim3 grid((size.x + block.x - 1) / block.x, (size.y + block.y - 1) / block.y);
    finalPixelColorsKernel<<<grid, block, 0, stream>>>(accum, out, size, numFrames);
}
