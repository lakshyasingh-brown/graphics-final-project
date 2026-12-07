#pragma once

// Port of Project 2's Camera::imagePlanePoint / generateRay.

#include "shared/math.cuh"
#include "shared/scenetypes.h"

namespace camera
{
    // Camera-space point on the image plane at depth k for pixel (row, col).
    // offset is the position inside the pixel ((0.5, 0.5) = centre). Row 0 is the top row.
    RT_HD float3 imagePlanePoint(const GPUCamera& cam, int width, int height,
                                 int row, int col, float k, float2 offset)
    {
        const float aspect = static_cast<float>(width) / static_cast<float>(height);
        const float V = 2.f * k * tanf(cam.heightAngle / 2.f);
        const float U = aspect * V;

        const float x = U * ((col + offset.x) / width - 0.5f);
        const float y = V * ((height - 1 - row + offset.y) / height - 0.5f);
        return make_float3(x, y, -k);
    }

    // Camera space -> world space (the inverse view matrix)
    RT_HD float3 cameraToWorldPoint(const GPUCamera& cam, float3 p)
    {
        return cam.position + p.x * cam.u + p.y * cam.v + p.z * cam.w;
    }

    // Pinhole ray (Camera::generateRay): returns the unit world-space direction
    RT_HD float3 generateRayDir(const GPUCamera& cam, int width, int height,
                                int row, int col, float2 offset = make_float2(0.5f, 0.5f))
    {
        const float3 p = cameraToWorldPoint(cam, imagePlanePoint(cam, width, height, row, col, 1.f, offset));
        return normalize(p - cam.position);
    }
}
