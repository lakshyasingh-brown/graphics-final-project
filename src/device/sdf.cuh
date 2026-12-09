#pragma once

// Port of Stephen's CPU signed distance functions (src-fractals/geometry/sdf.cpp, fractal.cpp)
// to plain CUDA types, usable from host and device (RT_HD).
//
// Everything here is in OBJECT space: every shape lives inside the unit box [-0.5, 0.5]^3,
// the same box the AABB in OptixRenderer::buildShapeGASes covers.
//
// Distance functions adapted from https://iquilezles.org/articles/distfunctions/
// Mandelbulb from https://iquilezles.org/articles/mandelbulb/ and https://www.shadertoy.com/view/ltfSWn
// Sphere tracing from https://www.cs.williams.edu/~morgan/cs371-f14/reading/implicit.pdf

#include "shared/math.cuh"
#include "shared/scenetypes.h"

namespace sdf
{
    // ---- Settings ------------------------------------------------------------------------

    struct MarchSettings
    {
        int   maxSteps = 256;                  // Settings/march-steps
        float epsilon  = 1e-4f;                // hit threshold, object units (CPU used 1e-5; too tight for float + fast math)
    };

    // Bound used to clip rays before marching: the unit box plus a little slack (Stephen's edge_value)
    constexpr float BOUND      = 0.5f + 1e-4f;
    constexpr float NORMAL_EPS = 1e-4f;

    // ---- Small float3 / float4 helpers (math.cuh only has the basics) -------------------

    RT_HD float3 abs3(float3 a)            { return make_float3(fabsf(a.x), fabsf(a.y), fabsf(a.z)); }
    RT_HD float3 max3(float3 a, float s)   { return make_float3(fmaxf(a.x, s), fmaxf(a.y, s), fmaxf(a.z, s)); }
    RT_HD float  maxComp(float3 a)         { return fmaxf(a.x, fmaxf(a.y, a.z)); }
    RT_HD float  length2(float x, float y) { return sqrtf(x * x + y * y); }

    // glm::mod: x - y * floor(x / y). Not fmodf, which truncates and breaks negative coordinates.
    RT_HD float  modf_glsl(float x, float y) { return x - y * floorf(x / y); }
    RT_HD float3 mod3(float3 a, float y)     { return make_float3(modf_glsl(a.x, y), modf_glsl(a.y, y), modf_glsl(a.z, y)); }

    RT_HD float4 min4(float4 a, float4 b)
    {
        return make_float4(fminf(a.x, b.x), fminf(a.y, b.y), fminf(a.z, b.z), fminf(a.w, b.w));
    }

    RT_HD float3 mix3(float3 a, float3 b, float t) { return a + (b - a) * t; }

    // ---- Primitive distance functions -----------------------------------------------------

    // Box centred at the origin with half-extents b
    RT_HD float box(float3 p, float3 b)
    {
        const float3 q = abs3(p) - b;
        return length(max3(q, 0.f)) + fminf(maxComp(q), 0.f);
    }

    // Radius 0.5
    RT_HD float sphere(float3 p)
    {
        return length(p) - 0.5f;
    }

    RT_HD float cube(float3 p)
    {
        return box(p, make_float3(0.5f, 0.5f, 0.5f));
    }

    // Height 1, radius 0.5
    RT_HD float cylinder(float3 p)
    {
        const float dx = fabsf(length2(p.x, p.z)) - 0.5f;
        const float dy = fabsf(p.y) - 0.5f;
        return fminf(fmaxf(dx, dy), 0.f) + length2(fmaxf(dx, 0.f), fmaxf(dy, 0.f));
    }

    // Capped cone, height 1: radius 0.5 at y = -0.5, apex at y = 0.5
    RT_HD float cone(float3 p)
    {
        const float qx = length2(p.x, p.z);
        const float qy = p.y;
        // k1 = (r2, h) = (0, 0.5), k2 = (r2 - r1, 2h) = (-0.5, 1)
        const float k1x = 0.f, k1y = 0.5f;
        const float k2x = -0.5f, k2y = 1.f;

        const float cax = qx - fminf(qx, (qy < 0.f) ? 0.5f : 0.f);
        const float cay = fabsf(qy) - 0.5f;

        const float k2k2 = k2x * k2x + k2y * k2y;
        const float h    = clampf(((k1x - qx) * k2x + (k1y - qy) * k2y) / k2k2, 0.f, 1.f);
        const float cbx  = qx - k1x + k2x * h;
        const float cby  = qy - k1y + k2y * h;

        const float s = (cbx < 0.f && cay < 0.f) ? -1.f : 1.f;
        return s * sqrtf(fminf(cax * cax + cay * cay, cbx * cbx + cby * cby));
    }

    // ---- Fractals ------------------------------------------------------------------------

    struct OrbitSample
    {
        float  distance;
        float4 trap;       // xyz: min |w| per axis, w: min |w|^2 over the iterations
    };

    // Power-8 Mandelbulb, scaled by 2.5 so it fits the unit box
    RT_HD OrbitSample mandelbulbSample(float3 p)
    {
        constexpr float TO_FRACTAL = 2.5f;
        constexpr float TO_OBJECT  = 1.f / TO_FRACTAL;
        constexpr int   ITERATIONS = 5;

        const float3 c = p * TO_FRACTAL;
        float3 w  = c;
        float  m  = dot(w, w);
        float  dz = 1.f;
        float4 trap = make_float4(fabsf(w.x), fabsf(w.y), fabsf(w.z), m);

        for (int i = 0; i < ITERATIONS && m < 256.f; ++i)
        {
            // Running derivative |dz/dc|: 8 r^7 dz + 1
            dz = 8.f * powf(m, 3.5f) * dz + 1.f;

            // z -> z^8 + c in spherical coordinates
            const float r = sqrtf(m);
            const float b = 8.f * acosf(r > 0.f ? clampf(w.y / r, -1.f, 1.f) : 1.f);
            const float a = 8.f * atan2f(w.x, w.z);
            const float r8 = (m * m) * (m * m);   // r^8 = m^4
            w = c + r8 * make_float3(sinf(b) * sinf(a), cosf(b), sinf(b) * cosf(a));

            trap = min4(trap, make_float4(fabsf(w.x), fabsf(w.y), fabsf(w.z), m));
            m = dot(w, w);
        }

        float distance = 0.25f * logf(m) * sqrtf(m) / dz * TO_OBJECT;
        if (m < 4.f)
            distance = -fabsf(distance);   // never escaped: inside the set (Stephen's interior fix)
        return {distance, trap};
    }

    RT_HD float mandelbulb(float3 p)
    {
        return mandelbulbSample(p).distance;
    }

    // Procedural colour from the orbit trap (Mandelbulb::getColorAt).
    // Takes the trap, so the caller decides where to sample (object-space hit point).
    RT_HD float3 mandelbulbColor(float4 trap)
    {
        float3 color = make_float3(0.15f, 0.15f, 0.15f);
        color = mix3(color, make_float3(0.10f, 0.20f, 0.30f), clampf(trap.y, 0.f, 1.f));
        color = mix3(color, make_float3(0.02f, 0.10f, 0.30f), clampf(trap.z * trap.z, 0.f, 1.f));
        color = mix3(color, make_float3(0.30f, 0.10f, 0.02f), clampf(powf(trap.w, 6.f), 0.f, 1.f));
        return color;
    }

    // Convenience: colour at an object-space point
    RT_HD float3 mandelbulbColorAt(float3 pObject)
    {
        return mandelbulbColor(mandelbulbSample(pObject).trap);
    }

    // Menger sponge, 4 levels, scaled to fit the unit box
    RT_HD float mengerSponge(float3 v)
    {
        constexpr int LEVELS = 4;

        const float3 p = v * 2.f;
        float d = box(p, make_float3(1.f, 1.f, 1.f));
        float s = 1.f;
        for (int i = 0; i < LEVELS; ++i)
        {
            const float3 a = mod3(p * s, 2.f) - make_float3(1.f, 1.f, 1.f);
            s *= 3.f;
            const float3 r = abs3(make_float3(1.f, 1.f, 1.f) - 3.f * abs3(a));
            const float da = fmaxf(r.x, r.y);
            const float db = fmaxf(r.y, r.z);
            const float dc = fmaxf(r.z, r.x);
            const float c  = (fminf(da, fminf(db, dc)) - 1.f) / s;
            d = fmaxf(d, c);
        }
        return d * 0.5f;
    }

    // ---- Dispatch ------------------------------------------------------------------------

    // Shapes that only exist as SDFs (no analytic or tessellated version)
    RT_HD bool isSdfOnly(int type)
    {
        return type == SHAPE_MANDELBULB || type == SHAPE_MENGERSPONGE;
    }

    // Signed distance for any ShapeType, object space
    RT_HD float distance(int type, float3 p)
    {
        switch (type)
        {
        case SHAPE_SPHERE:       return sphere(p);
        case SHAPE_CUBE:         return cube(p);
        case SHAPE_CYLINDER:     return cylinder(p);
        case SHAPE_CONE:         return cone(p);
        case SHAPE_MANDELBULB:   return mandelbulb(p);
        case SHAPE_MENGERSPONGE: return mengerSponge(p);
        default:                 return 1e30f;
        }
    }

    // ---- Normals -------------------------------------------------------------------------

    // Gradient of the distance field, tetrahedron technique (4 evaluations instead of 6):
    // https://iquilezles.org/articles/normalsSDF/
    // Returned normalized, in object space.
    RT_HD float3 normal(int type, float3 p, float h = NORMAL_EPS)
    {
        const float3 k0 = make_float3( 1.f, -1.f, -1.f);
        const float3 k1 = make_float3(-1.f, -1.f,  1.f);
        const float3 k2 = make_float3(-1.f,  1.f, -1.f);
        const float3 k3 = make_float3( 1.f,  1.f,  1.f);
        const float3 n = k0 * distance(type, p + k0 * h)
                       + k1 * distance(type, p + k1 * h)
                       + k2 * distance(type, p + k2 * h)
                       + k3 * distance(type, p + k3 * h);
        const float len = length(n);
        return len > 0.f ? n / len : make_float3(0.f, 1.f, 0.f);
    }

    // ---- Marching ------------------------------------------------------------------------

    // Slab test against [-BOUND, BOUND]^3. Returns false when the ray misses the box.
    RT_HD bool clipToBounds(float3 p, float3 d, float& tNear, float& tFar)
    {
        const float pa[3] = {p.x, p.y, p.z};
        const float da[3] = {d.x, d.y, d.z};
        tNear = -1e30f;
        tFar  =  1e30f;
        for (int axis = 0; axis < 3; ++axis)
        {
            if (fabsf(da[axis]) < 1e-12f)
            {
                if (pa[axis] < -BOUND || pa[axis] > BOUND)
                    return false;   // parallel to this slab and outside it
                continue;
            }
            const float inv = 1.f / da[axis];
            float t0 = (-BOUND - pa[axis]) * inv;
            float t1 = ( BOUND - pa[axis]) * inv;
            if (t0 > t1) { const float tmp = t0; t0 = t1; t1 = tmp; }
            tNear = fmaxf(tNear, t0);
            tFar  = fminf(tFar,  t1);
        }
        return tNear <= tFar;
    }

    // Sphere-trace the object-space ray p + t d against shape `type` over [tmin, tmax].
    // d does NOT need to be normalized (OptiX's object-space direction isn't), and t is measured
    // in units of d, so it matches the world-space t OptiX expects.
    // On a hit writes tHit and the object-space normal nHit and returns true.
    RT_HD bool march(int type, float3 p, float3 d, float tmin, float tmax,
                     const MarchSettings& ms, float& tHit, float3& nHit)
    {
        float tNear, tFar;
        if (!clipToBounds(p, d, tNear, tFar))
            return false;

        float       t  = fmaxf(tNear, tmin);
        const float t1 = fminf(tFar, tmax);
        if (t > t1)
            return false;

        const float dLen = length(d);
        if (dLen <= 0.f)
            return false;
        const float eps = ms.epsilon;

        // Starting inside the shape (refraction rays): march the negated field so we find the exit
        float dist = distance(type, p + d * t);
        const float sign = dist < 0.f ? -1.f : 1.f;
        dist *= sign;

        // Starting on the surface (secondary rays): step off it so we don't hit ourselves
        if (dist < eps)
        {
            t += 2.f * eps / dLen;
            dist = sign * distance(type, p + d * t);
        }

        // Sphere tracing: the field is a distance bound, so stepping by it never overshoots
        bool hit = false;
        for (int i = 0; i < ms.maxSteps && t <= t1; ++i)
        {
            if (dist < eps)
            {
                hit = true;
                break;
            }
            t   += dist / dLen;
            dist = sign * distance(type, p + d * t);
        }

        if (!hit || t > t1 || t <= tmin)
            return false;

        tHit = t;
        nHit = normal(type, p + d * t);   // always outward, like the analytic shapes' normals
        return true;
    }
}
