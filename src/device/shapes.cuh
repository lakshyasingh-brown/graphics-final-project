#pragma once

// Port of Project 2's unit-primitive intersections

#include "shared/math.cuh"
#include "shared/scenetypes.h"
#include "sdf.cuh"

namespace shapemath
{
    // Minimum t, and tolerance for edge / cap classification
    constexpr float EPS = 1e-4f;
    constexpr float INF = 1e30f;

    // Keeps the nearest candidate hit with t > tmin
    struct   Closest
    {
        float  t;
        float3 n;   // object space, not normalized
        float  tmin;

        RT_HD explicit Closest(float tmin_ = EPS) : t(INF), n(make_float3(0.f, 0.f, 0.f)), tmin(tmin_) {}

        RT_HD void consider(float tc, float3 nc)
        {
            if (tc > tmin && tc < t)
            {
                t = tc;
                n = nc;
            }
        }
        RT_HD bool found() const { return t < INF; }
    };

    // Real roots of A t^2 + B t + C = 0 (falls back to linear when A ~ 0).
    // Returns how many roots were written; t0 <= t1 when there are two.
    RT_HD int solveQuadratic(float A, float B, float C, float& t0, float& t1)
    {
        if (fabsf(A) < 1e-8f)
        {
            if (fabsf(B) < 1e-8f)
                return 0;
            t0 = t1 = -C / B;
            return 1;
        }
        float disc = B * B - 4.f * A * C;
        if (disc < 0.f)
            return 0;
        float sq = sqrtf(disc);
        t0 = (-B - sq) / (2.f * A);
        t1 = (-B + sq) / (2.f * A);
        return 2;
    }

    // x^2 + y^2 + z^2 = 0.25
    RT_HD void sphere(float3 p, float3 d, Closest& c)
    {
        float A = dot(d, d);
        float B = 2.f * dot(p, d);
        float C = dot(p, p) - 0.25f;
        float t0, t1;
        int roots = solveQuadratic(A, B, C, t0, t1);
        // On a sphere centred at the origin, the point itself is the normal
        if (roots >= 1) c.consider(t0, p + t0 * d);
        if (roots == 2) c.consider(t1, p + t1 * d);
    }

    // Six planes at +-0.5 on each axis
    RT_HD void cube(float3 p, float3 d, Closest& c)
    {
        const float pa[3] = {p.x, p.y, p.z};
        const float da[3] = {d.x, d.y, d.z};
        for (int axis = 0; axis < 3; ++axis)
        {
            if (fabsf(da[axis]) < 1e-8f)
                continue;
            int a1 = (axis + 1) % 3;
            int a2 = (axis + 2) % 3;
            for (int s = 0; s < 2; ++s)
            {
                float side = s ? 0.5f : -0.5f;
                float tc = (side - pa[axis]) / da[axis];
                float q1 = pa[a1] + tc * da[a1];
                float q2 = pa[a2] + tc * da[a2];
                if (q1 >= -0.5f - EPS && q1 <= 0.5f + EPS && q2 >= -0.5f - EPS && q2 <= 0.5f + EPS)
                {
                    float nv[3] = {0.f, 0.f, 0.f};
                    nv[axis] = s ? 1.f : -1.f;
                    c.consider(tc, make_float3(nv[0], nv[1], nv[2]));
                }
            }
        }
    }

    // Body: x^2 + z^2 = 0.25, -0.5 <= y <= 0.5.  Caps: y = +-0.5, x^2 + z^2 <= 0.25
    RT_HD void cylinder(float3 p, float3 d, Closest& c)
    {
        float A = d.x * d.x + d.z * d.z;
        float B = 2.f * (p.x * d.x + p.z * d.z);
        float C = p.x * p.x + p.z * p.z - 0.25f;
        float t0, t1;
        int roots = (A > 1e-8f) ? solveQuadratic(A, B, C, t0, t1) : 0;
        for (int i = 0; i < roots; ++i)
        {
            float tc = i == 0 ? t0 : t1;
            float3 q = p + tc * d;
            if (q.y >= -0.5f && q.y <= 0.5f)
                c.consider(tc, make_float3(q.x, 0.f, q.z));
        }
        if (fabsf(d.y) > 1e-8f)
        {
            for (int s = 0; s < 2; ++s)
            {
                float capY = s ? 0.5f : -0.5f;
                float tc = (capY - p.y) / d.y;
                float3 q = p + tc * d;
                if (q.x * q.x + q.z * q.z <= 0.25f)
                    c.consider(tc, make_float3(0.f, s ? 1.f : -1.f, 0.f));
            }
        }
    }

    // Body: x^2 + z^2 = 0.25 (0.5 - y)^2, -0.5 <= y <= 0.5.  Base: y = -0.5, x^2 + z^2 <= 0.25
    RT_HD void cone(float3 p, float3 d, Closest& c)
    {
        float k = 0.5f - p.y;
        float A = d.x * d.x + d.z * d.z - 0.25f * d.y * d.y;
        float B = 2.f * (p.x * d.x + p.z * d.z) + 0.5f * k * d.y;
        float C = p.x * p.x + p.z * p.z - 0.25f * k * k;
        float t0, t1;
        int roots = solveQuadratic(A, B, C, t0, t1);
        for (int i = 0; i < roots; ++i)
        {
            float tc = i == 0 ? t0 : t1;
            float3 q = p + tc * d;
            if (q.y >= -0.5f && q.y <= 0.5f)
            {
                float3 nc = make_float3(2.f * q.x, 0.5f * (0.5f - q.y), 2.f * q.z);
                if (dot(nc, nc) < 1e-12f)
                    nc = make_float3(0.f, 1.f, 0.f);   // apex: normal is undefined, point up
                c.consider(tc, nc);
            }
        }
        if (fabsf(d.y) > 1e-8f)
        {
            float tc = (-0.5f - p.y) / d.y;
            float3 q = p + tc * d;
            if (q.x * q.x + q.z * q.z <= 0.25f)
                c.consider(tc, make_float3(0.f, -1.f, 0.f));
        }
    }

    // SDF-only shapes: sphere-trace the distance field (sdf.cuh)
    RT_HD void sdfShape(int type, float3 p, float3 d, Closest& c, const sdf::MarchSettings& ms)
    {
        float  t;
        float3 n;
        if (sdf::march(type, p, d, c.tmin, c.t, ms, t, n))
            c.consider(t, n);
    }

    RT_HD void mandelbulb(float3 p, float3 d, Closest& c, const sdf::MarchSettings& ms)
    {
        sdfShape(SHAPE_MANDELBULB, p, d, c, ms);
    }

    RT_HD void mengersponge(float3 p, float3 d, Closest& c, const sdf::MarchSettings& ms)
    {
        sdfShape(SHAPE_MENGERSPONGE, p, d, c, ms);
    }

    // Dispatch on ShapeType. p, d: the object-space ray.
    // ms only matters for the SDF shapes; the default is used until Settings/march-steps is plumbed through.
    RT_HD void intersectObject(int type, float3 p, float3 d, Closest& c,
                               const sdf::MarchSettings& ms = sdf::MarchSettings())
    {
        switch (type)
        {
        case SHAPE_SPHERE:   sphere(p, d, c);           break;
        case SHAPE_CUBE:     cube(p, d, c);             break;
        case SHAPE_CYLINDER: cylinder(p, d, c);         break;
        case SHAPE_CONE:     cone(p, d, c);             break;

        case SHAPE_MANDELBULB:   mandelbulb(p, d, c, ms);   break;
        case SHAPE_MENGERSPONGE: mengersponge(p, d, c, ms); break;

        default: break;
        }
    }

    // ---- Texture coordinates -------------------------------------------------------------
    // Port of Project 2's surfaceUV
    // p is the OBJECT-space hit point
    // returns uv in [0, 1]^2, before the material's repeat.

    // u from the angle around the y axis, shared by sphere, cylinder and cone bodies.
    // Negated so u increases left-to-right when looking at the shape from outside.
    RT_HD float angleU(float3 p)
    {
        float theta = atan2f(p.z, p.x);        // [-pi, pi]
        float u = -theta / (2.f * rt::PI);     // [-0.5, 0.5]
        return (u < 0.f) ? u + 1.f : u;        // [0, 1]
    }

    // Side of a cylinder or cone: u around the axis, v = y + 0.5
    RT_HD float2 sideUV(float3 p)
    {
        return make_float2(angleU(p), p.y + 0.5f);
    }

    // Flat circular caps (cylinder top/bottom, cone base), oriented like the cube's y faces
    RT_HD float2 capUV(float3 p, bool top)
    {
        return top ? make_float2(p.x + 0.5f, -p.z + 0.5f)
                   : make_float2(p.x + 0.5f,  p.z + 0.5f);
    }

    RT_HD float2 sphereUV(float3 p)
    {
        // v from the latitude angle; clamp since p.y / 0.5 can drift just past +-1
        float phi = asinf(clampf(p.y / 0.5f, -1.f, 1.f));   // [-pi/2, pi/2]
        return make_float2(angleU(p), phi / rt::PI + 0.5f);
    }

    // The face is the axis with the largest |coordinate|. Each face is mapped as if
    // looking at it from outside: u to the right, v up (for top/bottom, "up" is the back/front).
    RT_HD float2 cubeUV(float3 p)
    {
        const float ax = fabsf(p.x), ay = fabsf(p.y), az = fabsf(p.z);

        if (ax >= ay && ax >= az)
            return (p.x > 0.f) ? make_float2(-p.z + 0.5f, p.y + 0.5f)    // +x
                               : make_float2( p.z + 0.5f, p.y + 0.5f);   // -x
        if (ay >= az)
            return (p.y > 0.f) ? make_float2(p.x + 0.5f, -p.z + 0.5f)    // +y
                               : make_float2(p.x + 0.5f,  p.z + 0.5f);   // -y
        return (p.z > 0.f) ? make_float2( p.x + 0.5f, p.y + 0.5f)        // +z
                           : make_float2(-p.x + 0.5f, p.y + 0.5f);       // -z
    }

    RT_HD float2 cylinderUV(float3 p)
    {
        if (fabsf(p.y) >= 0.5f - EPS)
            return capUV(p, p.y > 0.f);
        return sideUV(p);
    }

    RT_HD float2 coneUV(float3 p)
    {
        if (p.y <= -0.5f + EPS)
            return capUV(p, false);
        return sideUV(p);
    }

    RT_HD float2 surfaceUV(int type, float3 p)
    {
        switch (type)
        {
        case SHAPE_SPHERE:   return sphereUV(p);
        case SHAPE_CUBE:     return cubeUV(p);
        case SHAPE_CYLINDER: return cylinderUV(p);
        case SHAPE_CONE:     return coneUV(p);
        default:             return make_float2(0.f, 0.f);
        }
    }
}
