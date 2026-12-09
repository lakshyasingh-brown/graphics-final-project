#pragma once

// Data shared between the host (OptixRenderer) and the device programs (programs.cu).

// The host fills one LaunchParams per frame, uploads it to a device buffer and passes that
// buffer to optixLaunch(). On the device it is visible as `params` (programs.cu)

#include <optix.h>
#include <texture_types.h>   // cudaTextureObject_t

#include "math.cuh"
#include "scenetypes.h"

// Ray types: each one gets its own miss record and its own hitgroup record in the SBT
// Passed to optixTrace() as the SBT offset (and RAY_TYPE_COUNT as the SBT stride)
enum RayType : int
{
    RAY_TYPE_RADIANCE = 0,   // camera / reflection / refraction rays: return a color
    RAY_TYPE_SHADOW,         // shadow rays: only "is anything in the way?"
    RAY_TYPE_COUNT
};

// Deepest optixTrace nesting: camera ray -> shadow ray
// (each bounce adds one level), e.g. 1 + maxRecursiveDepth + 1.
// 1 - camera ray
// then 'n' number of maximum reflections
// Then at least one shadow ray
// camera + n reflections + shadow = 1 + n + 1.
constexpr unsigned int MAX_TRACE_DEPTH = 8;

// Where the samples go inside a pixel (Settings/super-sampler-pattern), used by
// sampling::sampleOffset (device/sampling.cuh). Deterministic patterns only; Project 2's
// "stratified" and "random" need random numbers and fall back to grid.
enum SuperSamplePattern : int
{
    SUPERSAMPLE_GRID = 0,
    SUPERSAMPLE_HALTON,
    SUPERSAMPLE_HAMMERSLEY,
};

// How the unit primitives are represented. Every scene shape is an instance (with its CTM) in a
// top-level IAS; this picks which bottom-level GAS the instances point to.
// Each kind has its own hitgroup records: instance sbtOffset = kind * RAY_TYPE_COUNT.
enum GeometryKind : int
{
    GEOMETRY_ANALYTIC = 0,   // one unit AABB per shape type + __intersection__shape (shapes.cuh)
    GEOMETRY_TRIANGLES,      // tessellated unit shapes (Project 5), built-in triangle intersection
    GEOMETRY_MESH,           // OBJ meshes: built-in triangles + __anyhit__alpha for texture cutouts (leaves)
    GEOMETRY_KIND_COUNT
};

// One scene primitive (the GPU version of Project 2's Shape): a unit primitive placed in
// the world by its CTM. Stored in an array indexed by optixGetInstanceI-d()
struct GPUShape
{
    int         type;            // ShapeType (scenetypes.h), or SHAPE_MESH
    Mat3x4      objectToWorld;   // CTM
    GPUMaterial material;
    int         meshIndex;       // into LaunchParams::objMeshes when type == SHAPE_MESH, else -1
};


struct LaunchParams
{
    // ---- Buffers (for output) ----------------------
    struct
    {
        // Running sum of all samples so far (when accumulating): divide by (frameID + 1) to display.
        float4* colorBuffer;

        int2 size;       // width, height in pixels; row 0 = top
        int  frameID;    // 0 on the first frame after the scene/camera changes; reset it to restart accumulation
    } frame;



    // ---- Camera ----------------------
    GPUCamera camera;   // filled with sceneconvert::toCamera() (used by camera.cuh)



    // ---- Scene -----------------------
    OptixTraversableHandle traversable;   // the top-level IAS from optixAccelBuild(), basically the BVH

    const GPUShape* shapes;    // device pointer, numShapes entries
    int             numShapes;

    // Tessellated unit shapes, indexed by ShapeType: interleaved [pos.xyz, normal.xyz] per vertex,
    // 3 vertices per triangle (no index buffer). Only set in GEOMETRY_TRIANGLES mode, else nullptr.
    const float* meshes[SHAPE_TYPE_COUNT];

    // OBJ meshes (GPUShape::meshIndex), device pointer, numObjMeshes entries
    const GPUMesh* objMeshes;
    int            numObjMeshes;

    const GPULight* lights;    // device pointer, numLights entries
    int             numLights;

    GPUGlobalData globalData;  // ka, kd, ks, kt

    // Volumes
    const GPUVolume* volumes;    // device pointer, numVolumes entries
    int              numVolumes;

    // One texture object per loaded image, indexed by GPUMaterial::textureIndex.
    // Device pointer, numTextures entries (nullptr / 0 until createTextures() fills it)
    const cudaTextureObject_t* textures;
    int                        numTextures;

    // ---- Features (from the .ini) ----
    int enableShadows;        // Feature/shadows
    int enableReflection;     // Feature/reflect
    int enableRefraction;     // Feature/refract
    int enableTextureMap;     // Feature/texture
    int samplesPerPixel;      // Settings/samples-per-pixel (1 when Feature/super-sample is off)
    int superSamplePattern;   // Settings/super-sampler-pattern (SuperSamplePattern)
    int maxRecursiveDepth;    // Settings/maximum-recursive-depth
    int onlyRenderNormals;    // Settings/only-render-normals
    int areaLightSamples;     // Settings/area-light-samples: 0 = full usteps x vsteps grid, N = N random cells per frame
    int marchSteps;           // Settings/march-steps: sphere-tracing step cap for the SDF fractals
    int volumeShadows;        // Feature/volume-shadows: opaque objects block light inside volumes (needs Feature/shadows)
};
