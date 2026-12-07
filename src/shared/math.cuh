#pragma once

// Small float3 / matrix helpers usable from both host (.cpp) and device (.cu) code
// glm stays on the host side so anything that crosses to the GPU uses these plain CUDA types

#include <vector_types.h>
#include <vector_functions.h>
#include <cmath>

#if defined(__CUDACC__)
#define RT_HD __host__ __device__ __forceinline__
#else
#define RT_HD inline
#endif

namespace rt
{
    constexpr float PI = 3.14159265358979f;

    // How far secondary rays (shadow, reflection) start off the surface
    constexpr float RAY_OFFSET = 1e-3f;
}

// ---- float3 arithmetic ----------------------------------------------------------

RT_HD float3 operator+(float3 a, float3 b) { return make_float3(a.x + b.x, a.y + b.y, a.z + b.z); }
RT_HD float3 operator-(float3 a, float3 b) { return make_float3(a.x - b.x, a.y - b.y, a.z - b.z); }
RT_HD float3 operator-(float3 a)           { return make_float3(-a.x, -a.y, -a.z); }
RT_HD float3 operator*(float3 a, float3 b) { return make_float3(a.x * b.x, a.y * b.y, a.z * b.z); }
RT_HD float3 operator*(float s, float3 a)  { return make_float3(s * a.x, s * a.y, s * a.z); }
RT_HD float3 operator*(float3 a, float s)  { return make_float3(s * a.x, s * a.y, s * a.z); }
RT_HD float3 operator/(float3 a, float s)  { return make_float3(a.x / s, a.y / s, a.z / s); }
RT_HD float3& operator+=(float3& a, float3 b) { a.x += b.x; a.y += b.y; a.z += b.z; return a; }

RT_HD float  dot(float3 a, float3 b)   { return a.x * b.x + a.y * b.y + a.z * b.z; }
RT_HD float3 cross(float3 a, float3 b) { return make_float3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
RT_HD float  length(float3 a)          { return sqrtf(dot(a, a)); }
RT_HD float3 normalize(float3 a)       { return a / length(a); }

RT_HD float clampf(float x, float lo, float hi) { return fminf(fmaxf(x, lo), hi); }

// Mirror `incident` about `normal` (normal must be unit length)
RT_HD float3 reflect(float3 incident, float3 normal) { return incident - 2.f * dot(normal, incident) * normal; }

// ---- Affine 3x4 matrix (row-major, same layout OptiX uses for instance transforms) ----

struct Mat3x4
{
    float4 r0, r1, r2;   // rows; .w holds the translation column
};
