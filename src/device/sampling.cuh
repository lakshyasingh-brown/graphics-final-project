#pragma once

// Port of Project 2's sampling/supersampling.cpp, reworked for the GPU

#include "shared/math.cuh"
#include "shared/LaunchParams.h"   // SuperSamplePattern

namespace sampling
{

    // For Quasi Monte Carlo: digits of i in `base`, mirrored about the decimal point
    RT_HD float radicalInverse(int i, int base)
    {
        if (base < 2)
            return 0.f;

        float result = 0.f;
        float weight = 1.f / base;
        while (i > 0)
        {
            int digit = i % base;       // the last digit in the given base
            result += digit * weight;   // add it with its reflected fractional weight
            i /= base;                  // move to the next digit
            weight /= base;             // 1/b, 1/b^2, ...
        }
        return result;
    }

    // Converts a total sample count into the side length of the sample grid.
    // 16 -> 4 (4x4 = 16), 10 -> 4 (rounds up to 16), 0 or negative -> 1.
    // Every pattern takes side * side samples, as in Project 2.
    RT_HD int samplesPerSide(int samplesPerPixel)
    {
        const int total = samplesPerPixel > 1 ? samplesPerPixel : 1;
        int side = static_cast<int>(ceilf(sqrtf(static_cast<float>(total))));

        // Guard against sqrt rounding either way
        while (side > 1 && (side - 1) * (side - 1) >= total)
            --side;
        while (side * side < total)
            ++side;
        return side;
    }

    // Position of sample i (0 <= i < side * side) inside the pixel, in [0, 1)^2.
    //   shift: offset added to Halton / Hammersley.
    RT_HD float2 sampleOffset(int pattern, int i, int side, float2 shift = make_float2(0.f, 0.f))
    {
        const float cellSize = 1.f / static_cast<float>(side);
        const int count = side * side;

        switch (pattern)
        {
        case SUPERSAMPLE_GRID:
        {
            const int sx = i % side;   // column of cell i
            const int sy = i / side;   // row of cell i
            return make_float2((sx + 0.5f) * cellSize, (sy + 0.5f) * cellSize);
        }

        case SUPERSAMPLE_HALTON:
        {
            // Project 2 indexed Halton from 1 (index 0 is (0, 0) in every base)
            float x = radicalInverse(i + 1, 2) + shift.x;
            float y = radicalInverse(i + 1, 3) + shift.y;
            return make_float2(x - floorf(x), y - floorf(y));   // wrap [0, 2) back into [0, 1)
        }

        case SUPERSAMPLE_HAMMERSLEY:
        {
            float x = (i + 0.5f) / count + shift.x;
            float y = radicalInverse(i, 2) + shift.y;
            return make_float2(x - floorf(x), y - floorf(y));
        }

        default:
            return make_float2(0.5f, 0.5f);   // one centred sample
        }
    }
}
