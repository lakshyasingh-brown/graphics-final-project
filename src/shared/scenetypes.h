#pragma once

// GPU-friendly mirrors of the scene structs in scene/scenedata.h.
// RenderData with the helpers in scene/sceneconvert.h.

#include "math.cuh"

// PrimitiveType in scene/scenedata.h
enum ShapeType : int
{
    SHAPE_CUBE = 0,
    SHAPE_CONE,
    SHAPE_CYLINDER,
    SHAPE_SPHERE,
    SHAPE_MANDELBULB,
    SHAPE_MENGERSPONGE,
    SHAPE_TYPE_COUNT
};

// Triangle mesh loaded from an OBJ file. Not a unit shape: it has its own GAS and its data
// lives in LaunchParams::objMeshes[GPUShape::meshIndex]. Kept out of SHAPE_TYPE_COUNT so the
// per-unit-shape arrays and loops don't include it.
constexpr int SHAPE_MESH = SHAPE_TYPE_COUNT;

// Per-mesh data the hit programs need (the vertex positions only live in the GAS).
// Unindexed: 3 corners per triangle, corner k of triangle i at [3 * i + k].
struct GPUMesh
{
    const float3* normals;      // per corner, object space (flat face normals if the OBJ had none)
    const float2* uvs;          // per corner, or nullptr if the OBJ has no texture coordinates
    int           numTriangles;
    int           alphaCutout;  // 1 = discard hits where the texture's alpha < 0.5 (__anyhit__alpha)
};

// LightType in scene/scenedata.h
enum LightKind : int
{
    LIGHTKIND_POINT = 0,
    LIGHTKIND_DIRECTIONAL,
    LIGHTKIND_SPOT,
    LIGHTKIND_AREA,   // rectangle pos + s*uvec + t*vvec, sampled per cell for soft shadows
};

struct GPUMaterial
{
    float3 cAmbient;
    float3 cDiffuse;
    float3 cSpecular;
    float  shininess;
    float3 cReflective;
    float3 cTransparent;
    float  ior;
    float  blend;

    // Texture map (SceneMaterial::textureMap)
    int    textureIndex;   // into LaunchParams::textures; -1 = no texture (set by the renderer, not sceneconvert)
    float2 repeat;         // (repeatU, repeatV): need to multiply the shape's uv by this before the lookup
};

struct GPULight
{
    int    type;       // LightKind
    float3 color;
    float3 function;   // attenuation (c1, c2, c3)
    float3 pos;        // world space (unused for directional)
    float3 dir;        // world space (unused for point)
    float  penumbra;   // radians
    float  angle;      // radians

    // Area lights only: pos is the corner, uvec / vvec the edges (world space),
    // split into usteps x vsteps cells
    float3 uvec;
    float3 vvec;
    int    usteps;
    int    vsteps;
};

// Volume Struct
struct GPUVolume
{
    int    shape_type;       // ShapeType
    Mat3x4 objectToWorld;    // CTM
    Mat3x4 worldToObject;    // inverse CTM (density lookup + entry/exit test)

    float sigma_a, sigma_s, g;
    float target_step_size_, target_light_step_size_;

    int   use_fbm;           // 1 = fBm, 0 = classic remap
    float procedural_noise_frequency;
    int   num_octaves;
    float lunarcity;
    float H_fractal_increments;
    float falloff_start;
};

// SceneGlobalData
struct GPUGlobalData
{
    float ka, kd, ks, kt;
};

// Camera basis from Camera::computeView in Project 2
struct GPUCamera
{
    float3 position;
    float3 u;              // right (unit)
    float3 v;              // up    (unit)
    float3 w;              // back  (unit, camera looks along -w)
    float  heightAngle;    // radians
};
