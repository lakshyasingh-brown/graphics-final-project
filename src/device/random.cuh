#pragma once

// Small per-thread random numbers for the device code (volume jitter, area-light sampling).
// Replaces the thread_local std::mt19937 generators from Sam's CPU ray tracer.

#include "shared/math.cuh"

#include <cstring>   // memcpy

namespace rng
{
    // PCG hash (Jarzynski & Olano 2020): one 32-bit state per ray
    struct Rng
    {
        unsigned int state;

        RT_HD float next()   // [0, 1)
        {
            state = state * 747796405u + 2891336453u;
            unsigned int word = ((state >> ((state >> 28u) + 4u)) ^ state) * 277803737u;
            word = (word >> 22u) ^ word;
            return (word >> 8) * (1.f / 16777216.f);
        }
    };

    // Different stream for every pixel, frame and sample so accumulation averages the noise out
    RT_HD Rng makeRng(unsigned int pixelIndex, unsigned int frameID, unsigned int sampleIndex)
    {
        Rng r{pixelIndex * 9781u + frameID * 6271u + sampleIndex * 26699u + 1u};
        r.next();
        r.next();
        return r;
    }

    // Mixes a float3's bits into one seed: lets a hit point pick its own stream
    // (closest-hit has no sample index, but every supersample hits a slightly different point)
    RT_HD unsigned int hashFloat3(float3 p)
    {
        unsigned int h = 2166136261u;
        const float v[3] = {p.x, p.y, p.z};
        for (int i = 0; i < 3; ++i)
        {
            unsigned int bits;
            memcpy(&bits, &v[i], sizeof(bits));
            h = (h ^ bits) * 16777619u;
        }
        return h;
    }
}
