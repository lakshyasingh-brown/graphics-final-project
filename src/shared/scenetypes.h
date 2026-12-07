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
    SHAPE_TYPE_COUNT
};

// LightType in scene/scenedata.h
enum LightKind : int
{
    LIGHTKIND_POINT = 0,
    LIGHTKIND_DIRECTIONAL,
    LIGHTKIND_SPOT,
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
