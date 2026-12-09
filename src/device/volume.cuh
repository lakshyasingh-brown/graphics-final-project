#pragma once

// Port of Sam's CPU volume renderer (raytracer/objects/volume.cpp + the compositing loop in
// RayTracer::traceRay) to the GPU.
//
// What changed from the CPU version:
//   - Shape::intersect_range  -> intersectRange(): two shapemath::intersectObject queries
//                                (the volume shapes are convex, so at most an entry and an exit)
//   - Shape::edge_distance    -> edgeDistance()
//   - glm::perlin             -> perlin(): line-by-line port of glm's classic Perlin noise
//   - thread_local mt19937    -> Rng: small per-pixel PCG generator seeded by the caller
//   - get_incident_light_info -> lighting::sampleLight (same direction / distance / attenuation)
//
// Rays passed in here must have a UNIT direction: then every t is a world-space distance and
// Sam's "t *= length(world_ray.dir)" rescale is not needed.

#include "shared/math.cuh"
#include "shared/scenetypes.h"
#include "shapes.cuh"
#include "lighting.cuh"
#include "random.cuh"

namespace volume
{
    // Same knobs as Sam's Volume class
    constexpr int   MAX_STEPS           = 512;     // cap on view-ray and light-ray march steps
    constexpr float LOWEST_ATTENUATION  = 1e-3f;   // below this, play Russian roulette
    constexpr float ROULETTE_D          = 5.f;     // survive 1 in D times, D times stronger
    constexpr bool  JITTER              = true;    // random offset inside each step (noise instead of banding)
    constexpr int   MAX_VOLUMES_PER_RAY = 8;       // volumes composited per ray (extra ones are ignored)

    // ---- Random numbers (shared with area lights, see random.cuh) ----------------------------

    using rng::Rng;
    using rng::makeRng;

    // ---- Transforms (Mat3x4 is row-major, .w = translation) ----------------------------------

    RT_HD float3 xformPoint(const Mat3x4& m, float3 p)
    {
        return make_float3(m.r0.x * p.x + m.r0.y * p.y + m.r0.z * p.z + m.r0.w,
                           m.r1.x * p.x + m.r1.y * p.y + m.r1.z * p.z + m.r1.w,
                           m.r2.x * p.x + m.r2.y * p.y + m.r2.z * p.z + m.r2.w);
    }

    RT_HD float3 xformVector(const Mat3x4& m, float3 v)
    {
        return make_float3(m.r0.x * v.x + m.r0.y * v.y + m.r0.z * v.z,
                           m.r1.x * v.x + m.r1.y * v.y + m.r1.z * v.z,
                           m.r2.x * v.x + m.r2.y * v.y + m.r2.z * v.z);
    }

    // ---- Perlin noise: port of glm::perlin(vec3) (glm/gtc/noise.inl) -------------------------

    RT_HD float fract(float x)   { return x - floorf(x); }
    RT_HD float mod289(float x)  { return x - floorf(x * (1.f / 289.f)) * 289.f; }
    RT_HD float permute(float x) { return mod289((x * 34.f + 1.f) * x); }
    RT_HD float mixf(float a, float b, float t) { return a + (b - a) * t; }
    RT_HD float fade(float t)    { return t * t * t * (t * (t * 6.f - 15.f) + 10.f); }

    // Roughly [-1, 1]
    RT_HD float perlin(float3 P)
    {
        const float3 Pi0 = make_float3(mod289(floorf(P.x)),       mod289(floorf(P.y)),       mod289(floorf(P.z)));
        const float3 Pi1 = make_float3(mod289(floorf(P.x) + 1.f), mod289(floorf(P.y) + 1.f), mod289(floorf(P.z) + 1.f));
        const float3 Pf0 = make_float3(fract(P.x), fract(P.y), fract(P.z));
        const float3 Pf1 = Pf0 - make_float3(1.f, 1.f, 1.f);

        // Lane L of glm's vec4s is the corner (x = L & 1, y = L & 2); k picks the z layer
        const float ix[4] = {Pi0.x, Pi1.x, Pi0.x, Pi1.x};
        const float iy[4] = {Pi0.y, Pi0.y, Pi1.y, Pi1.y};

        float n[2][4];   // gradient . offset for every corner
        for (int L = 0; L < 4; ++L)
        {
            const float ixy = permute(permute(ix[L]) + iy[L]);
            for (int k = 0; k < 2; ++k)
            {
                const float v = permute(ixy + (k ? Pi1.z : Pi0.z));

                float gx = v * (1.f / 7.f);
                float gy = fract(floorf(gx) * (1.f / 7.f)) - 0.5f;
                gx = fract(gx);
                const float gz = 0.5f - fabsf(gx) - fabsf(gy);
                const float sz = gz <= 0.f ? 1.f : 0.f;            // step(gz, 0)
                gx -= sz * ((gx >= 0.f ? 1.f : 0.f) - 0.5f);       // step(0, gx) - 0.5
                gy -= sz * ((gy >= 0.f ? 1.f : 0.f) - 0.5f);

                float3 g = make_float3(gx, gy, gz);
                g = (1.79284291400159f - 0.85373472095314f * dot(g, g)) * g;   // taylorInvSqrt

                const float3 offset = make_float3((L & 1) ? Pf1.x : Pf0.x,
                                                  (L & 2) ? Pf1.y : Pf0.y,
                                                  k       ? Pf1.z : Pf0.z);
                n[k][L] = dot(g, offset);
            }
        }

        const float fx = fade(Pf0.x), fy = fade(Pf0.y), fz = fade(Pf0.z);
        float nz[4];
        for (int L = 0; L < 4; ++L)
            nz[L] = mixf(n[0][L], n[1][L], fz);
        const float ny0 = mixf(nz[0], nz[2], fy);
        const float ny1 = mixf(nz[1], nz[3], fy);
        return 2.2f * mixf(ny0, ny1, fx);
    }

    // ---- Shape helpers -----------------------------------------------------------------------

    // Normalized distance from the centre: 0 at the centre, 1 on the surface (Shape::edge_distance)
    RT_HD float edgeDistance(int shapeType, float3 p)
    {
        switch (shapeType)
        {
        case SHAPE_SPHERE:   return length(p) / 0.5f;
        case SHAPE_CUBE:     return fmaxf(fabsf(p.x), fmaxf(fabsf(p.y), fabsf(p.z))) / 0.5f;
        case SHAPE_CYLINDER:
        case SHAPE_CONE:     return fmaxf(sqrtf(p.x * p.x + p.z * p.z), fabsf(p.y)) / 0.5f;
        default:             return 1.f;
        }
    }

    // Is the object-space point inside the unit volume shape?
    RT_HD bool insideUnitShape(int shapeType, float3 p)
    {
        const float r = sqrtf(p.x * p.x + p.z * p.z);
        switch (shapeType)
        {
        case SHAPE_SPHERE:   return dot(p, p) <= 0.25f;
        case SHAPE_CUBE:     return fmaxf(fabsf(p.x), fmaxf(fabsf(p.y), fabsf(p.z))) <= 0.5f;
        case SHAPE_CYLINDER: return fabsf(p.y) <= 0.5f && r <= 0.5f;
        case SHAPE_CONE:     return fabsf(p.y) <= 0.5f && r <= 0.5f * (0.5f - p.y);   // radius 0.5 at the base, 0 at the apex
        default:             return false;
        }
    }

    // Where a world ray (unit dir) enters and leaves the volume (Volume::intersectRange).
    // Starting inside gives t0 = 0. False if the ray never touches the volume ahead of it.
    RT_HD bool intersectRange(const GPUVolume& v, float3 origin, float3 dir, float& t0, float& t1)
    {
        // Object-space ray; dir is not renormalized, so t stays a world-space distance
        const float3 p = xformPoint(v.worldToObject, origin);
        const float3 d = xformVector(v.worldToObject, dir);

        shapemath::Closest first;
        shapemath::intersectObject(v.shape_type, p, d, first);
        if (!first.found())
            return false;

        // Starting inside: march from here to the exit. Test the origin directly rather than
        // looking for a second hit, which near the cube's edges can find the same exit twice
        // (the edge tolerance in shapemath::cube) and leave just a sliver to march.
        if (insideUnitShape(v.shape_type, p))
        {
            t0 = 0.f;
            t1 = first.t;
            return true;
        }

        // Outside (convex shape): the first hit is the entry, the next one the exit
        shapemath::Closest second(first.t + shapemath::EPS);
        shapemath::intersectObject(v.shape_type, p, d, second);
        t0 = first.t;
        t1 = second.found() ? second.t : first.t;   // no exit: grazing hit, nothing to march
        return true;
    }

    // ---- Medium ------------------------------------------------------------------------------

    // Henyey-Greenstein; g = 0 is isotropic
    RT_HD float phase(float g, float cosTheta)
    {
        const float g2 = g * g;
        const float denom = 1.f + g2 - 2.f * g * cosTheta;
        return (1.f - g2) / (4.f * rt::PI * denom * sqrtf(denom));
    }

    // Density in [0, 1] at a world point (Volume::density)
    RT_HD float density(const GPUVolume& v, float3 worldPoint)
    {
        const float3 objectPoint = xformPoint(v.worldToObject, worldPoint);
        float3 noisePoint = objectPoint * v.procedural_noise_frequency;

        float noise = 0.f;
        if (v.use_fbm)
        {
            // fBm: add finer and finer layers of noise
            for (int i = 0; i < v.num_octaves; ++i)
            {
                noise += perlin(noisePoint) * powf(v.lunarcity, -v.H_fractal_increments * i);
                noisePoint = noisePoint * v.lunarcity;
            }
        }
        else
        {
            noise = perlin(noisePoint);
        }

        // Fade out towards the boundary: smoothstep(falloff_start, 1, distance)
        const float distance = fminf(1.f, edgeDistance(v.shape_type, objectPoint));
        const float t = clampf((distance - v.falloff_start) / (1.f - v.falloff_start), 0.f, 1.f);
        const float falloff = 1.f - t * t * (3.f - 2.f * t);

        return v.use_fbm ? fmaxf(0.f, noise) * falloff
                         : (1.f + noise) * 0.5f * falloff;
    }

    // ---- Shading -----------------------------------------------------------------------------

    // March the view ray from t0 to t1 and composite over `background` (Volume::shade)
    //   isOccluded(origin, dir, maxDist): true when an opaque surface blocks the light, so
    //   objects inside or near the volume cast shadows into it (light shafts). Pass a lambda
    //   that always returns false to skip it.
    template <typename OcclusionFn>
    RT_HD float3 shade(const GPUVolume& v, float3 origin, float3 dir, float t0, float t1,
                       float3 background, const GPULight* lights, int numLights, Rng& rng,
                       const OcclusionFn& isOccluded)
    {
        const float distance = t1 - t0;
        if (distance <= 0.f)
            return background;

        const float sigmaT   = v.sigma_a + v.sigma_s;   // extinction = absorption + out-scattering
        const int   numSteps = min(MAX_STEPS, (int)ceilf(distance / v.target_step_size_));
        const float stepSize = distance / numSteps;     // exact stride, no gap at the end

        const float within = JITTER ? rng.next() : 0.5f;   // where in each step we sample

        float  transmission = 1.f;
        float3 volumeColor  = make_float3(0.f, 0.f, 0.f);

        for (int step = 0; step < numSteps; ++step)
        {
            const float  t       = t0 + stepSize * (step + within);
            const float3 sample  = origin + t * dir;
            const float  dens    = density(v, sample);
            const float  sampleT = expf(-stepSize * sigmaT * dens);   // Beer's law for this step

            if (dens > 0.f)
            {
                for (int i = 0; i < numLights; ++i)
                {
                    lighting::LightSample ls;
                    if (!lighting::sampleLight(lights[i], sample, ls))
                        continue;

                    const float cosTheta = dot(dir, ls.L);

                    // March towards the light until it leaves the volume (or reaches the light)
                    float lt0, lt1;
                    if (!intersectRange(v, sample, ls.L, lt0, lt1))
                        continue;
                    const float marchEnd = fminf(lt1, ls.distance);
                    if (marchEnd <= 0.f)
                        continue;

                    // An opaque surface between this sample and the light: no light reaches it
                    if (isOccluded(sample, ls.L, ls.distance))
                        continue;

                    const int   lightSteps  = min(MAX_STEPS, (int)ceilf(marchEnd / v.target_light_step_size_));
                    const float lightStride = marchEnd / lightSteps;

                    float tau = 0.f;   // optical depth (sum of densities) towards the light
                    for (int ls_i = 0; ls_i < lightSteps; ++ls_i)
                        tau += density(v, sample + (lightStride * (ls_i + 0.5f)) * ls.L);

                    const float lightAtten   = expf(-tau * sigmaT * lightStride);
                    const float halfStepAtten = expf(-stepSize * 0.5f * sigmaT * dens);

                    float3 contribution = (lightAtten * halfStepAtten) * ls.intensity;
                    contribution = contribution * (v.sigma_s * dens * phase(v.g, cosTheta) * stepSize);
                    volumeColor += transmission * contribution;
                }
            }

            transmission *= sampleT;

            // Too dark to matter: Russian roulette instead of a hard cutoff
            if (transmission < LOWEST_ATTENUATION)
            {
                if (rng.next() > 1.f / ROULETTE_D)
                    break;
                transmission *= ROULETTE_D;
            }
        }

        return transmission * background + volumeColor;
    }

    // Every volume the ray passes through, composited farthest first over `color`
    // (the loop at the end of Sam's RayTracer::traceRay).
    //   surfaceT: distance to the opaque surface the ray hit, or a huge value on a miss
    template <typename OcclusionFn>
    RT_HD float3 applyVolumes(const GPUVolume* volumes, int numVolumes,
                              float3 origin, float3 dir, float surfaceT, float3 color,
                              const GPULight* lights, int numLights, Rng& rng,
                              const OcclusionFn& isOccluded)
    {
        int   idx[MAX_VOLUMES_PER_RAY];
        float span0[MAX_VOLUMES_PER_RAY], span1[MAX_VOLUMES_PER_RAY];
        int   count = 0;

        for (int i = 0; i < numVolumes && count < MAX_VOLUMES_PER_RAY; ++i)
        {
            float t0, t1;
            if (!intersectRange(volumes[i], origin, dir, t0, t1))
                continue;
            if (surfaceT <= t0)            // surface in front: volume hidden
                continue;
            t1 = fminf(t1, surfaceT);      // surface inside the volume: stop the march there

            // Insertion sort, farthest entry first
            int j = count++;
            while (j > 0 && span0[j - 1] < t0)
            {
                idx[j] = idx[j - 1];
                span0[j] = span0[j - 1];
                span1[j] = span1[j - 1];
                --j;
            }
            idx[j] = i;
            span0[j] = t0;
            span1[j] = t1;
        }

        for (int k = 0; k < count; ++k)
            color = shade(volumes[idx[k]], origin, dir, span0[k], span1[k], color, lights, numLights, rng,
                          isOccluded);
        return color;
    }
}
