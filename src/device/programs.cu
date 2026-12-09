// OptiX device programs.

//   shapes.cuh   - shapemath::intersectObject / surfaceUV (sphere, cube, cylinder, cone)
//   lighting.cuh - lighting::phong
//   camera.cuh   - camera::generateRayDir

#include <optix.h>

#include "shared/LaunchParams.h"
#include "shapes.cuh"
#include "lighting.cuh"
#include "camera.cuh"
#include "sampling.cuh"
#include "volume.cuh"

extern "C" __constant__ LaunchParams params;

// ---------------------------------------------------------------------------------------------
// Hit helpers: work the same in both geometry modes (analytic AABB or tessellated triangles).
// ---------------------------------------------------------------------------------------------

static __forceinline__ __device__ void setPayloadColor(float3 c)
{
    optixSetPayload_0(__float_as_uint(c.x));
    optixSetPayload_1(__float_as_uint(c.y));
    optixSetPayload_2(__float_as_uint(c.z));
}

// The scene shape that was hit (each shape is one instance, instanceId = its index)
static __forceinline__ __device__ const GPUShape& hitShape()
{
    return params.shapes[optixGetInstanceId()];
}

// World-space unit normal at the hit point
// The OBJ mesh that was hit, or nullptr for unit shapes
static __forceinline__ __device__ const GPUMesh* hitMesh()
{
    const int m = hitShape().meshIndex;
    return (m >= 0 && m < params.numObjMeshes) ? &params.objMeshes[m] : nullptr;
}

static __forceinline__ __device__ float2 operator*(float s, float2 a) { return make_float2(s * a.x, s * a.y); }
static __forceinline__ __device__ float2 operator+(float2 a, float2 b) { return make_float2(a.x + b.x, a.y + b.y); }

// Interpolate a per-corner attribute of the hit triangle with its barycentrics
template <typename T>
static __forceinline__ __device__ T interpolateCorners(const T* perCorner)
{
    const T* c = perCorner + optixGetPrimitiveIndex() * 3;
    const float2 b = optixGetTriangleBarycentrics();
    return (1.f - b.x - b.y) * c[0] + b.x * c[1] + b.y * c[2];
}

// Texture coordinates of an OBJ mesh hit (interpolated vt), or (0, 0) without uvs
static __forceinline__ __device__ float2 hitMeshUV(const GPUMesh& mesh)
{
    return mesh.uvs ? interpolateCorners(mesh.uvs) : make_float2(0.f, 0.f);
}

// Texture lookup with the material's repeat. Image row 0 is the top but v = 0 is the bottom,
// hence 1 - v (as in Project 2). The texture wraps, so uv * repeat > 1 tiles the image.
static __forceinline__ __device__ float4 sampleTexture(const GPUMaterial& material, float2 uv)
{
    return tex2D<float4>(params.textures[material.textureIndex],
                         uv.x * material.repeat.x,
                         (1.f - uv.y) * material.repeat.y);
}

static __forceinline__ __device__ float3 hitWorldNormal()
{
    float3 nObj;
    if (const GPUMesh* mesh = hitMesh())
    {
        // OBJ mesh: the file's vertex normals (or flat ones), interpolated
        nObj = interpolateCorners(mesh->normals);
    }
    else if (optixIsTriangleHit())
    {
        // Tessellated: interpolate the vertex normals of the hit triangle with its barycentrics
        const float* mesh = params.meshes[hitShape().type];
        const float* v = mesh + optixGetPrimitiveIndex() * 3 * 6;   // 3 vertices x [pos.xyz, normal.xyz]
        const float3 n0 = make_float3(v[3],  v[4],  v[5]);
        const float3 n1 = make_float3(v[9],  v[10], v[11]);
        const float3 n2 = make_float3(v[15], v[16], v[17]);
        const float2 b = optixGetTriangleBarycentrics();
        nObj = (1.f - b.x - b.y) * n0 + b.x * n1 + b.y * n2;
    }
    else
    {
        // Analytical: the object-space normal __intersection__shape reported as attributes
        nObj = make_float3(__uint_as_float(optixGetAttribute_0()),
                           __uint_as_float(optixGetAttribute_1()),
                           __uint_as_float(optixGetAttribute_2()));
    }
    // Object -> world with the instance's CTM: (M^-1)^T n
    return normalize(optixTransformNormalFromObjectToWorldSpace(nObj));
}

// Shadow ray for volume samples: does an opaque surface block the light?
// Volumes aren't in the acceleration structure, so this only sees real geometry (fractals included).
static __forceinline__ __device__ bool volumeOcclusion(float3 origin, float3 dir, float maxDist)
{
    if (!params.enableShadows || !params.volumeShadows)
        return false;

    unsigned int occluded = 0;   // set to 1 by __closesthit__shadow
    optixTrace(params.traversable,
               origin, dir,
               rt::RAY_OFFSET, maxDist, 0.f,
               OptixVisibilityMask(255),
               OPTIX_RAY_FLAG_TERMINATE_ON_FIRST_HIT,
               RAY_TYPE_SHADOW,
               RAY_TYPE_COUNT,
               RAY_TYPE_SHADOW,
               occluded);
    return occluded != 0;
}

// ---------------------------------------------------------------------------------------------
// Raygen
// ---------------------------------------------------------------------------------------------

extern "C" __global__ void __raygen__renderFrame()
{
    // This thread's pixel
    const int ix = optixGetLaunchIndex().x;
    const int iy = optixGetLaunchIndex().y;

    const GPUCamera &camera = params.camera;
    const int i = ix + iy * params.frame.size.x;

    // Supersampling: side * side camera rays per pixel, averaged (side = 1 -> one centred ray)
    const int side    = sampling::samplesPerSide(params.samplesPerPixel);
    const int samples = side * side;

    float3 sum = make_float3(0.f, 0.f, 0.f);
    for (int s = 0; s < samples; ++s)
    {
        // Where in the pixel this ray goes; a single sample stays in the centre
        const float2 offset = (samples == 1) ? make_float2(0.5f, 0.5f)
                                             : sampling::sampleOffset(params.superSamplePattern, s, side);

        // Generate the ray direction
        const float3 rayDir = camera::generateRayDir(camera, params.frame.size.x, params.frame.size.y, iy, ix, offset);

        // The payload: r,g,b as raw bits
        unsigned int p0 = 0, p1 = 0, p2 = 0, p3 = 0;

        optixTrace(params.traversable,
                   camera.position, rayDir,
                   0.f, 1e20f, 0.f,
                   OptixVisibilityMask(255),
                   OPTIX_RAY_FLAG_NONE,   // any-hit only runs on alpha-cutout meshes (per-GAS flag)
                   RAY_TYPE_RADIANCE,           // SBT offset
                   RAY_TYPE_COUNT,              // SBT stride
                   RAY_TYPE_RADIANCE,           // miss index
                   p0, p1, p2, p3);

        float3 c = make_float3(__uint_as_float(p0), __uint_as_float(p1), __uint_as_float(p2));
        if (params.numVolumes > 0)
        {
            volume::Rng rng = volume::makeRng(i, params.frame.frameID, s);
            c = volume::applyVolumes(params.volumes, params.numVolumes,
                                     camera.position, rayDir, __uint_as_float(p3), c,
                                     params.lights, params.numLights, rng,
                                     volumeOcclusion);
        }
        sum += c;
    }

    // Box filter: plain average of the samples
    const float3 color = sum / static_cast<float>(samples);

    // Only overwrite on the first frame
    if (params.frame.frameID == 0)
        params.frame.colorBuffer[i]  = make_float4(color.x, color.y, color.z, 1.f);
    else
    {
        float4& acc = params.frame.colorBuffer[i];
        acc = make_float4(acc.x + color.x, acc.y + color.y, acc.z + color.z, acc.w + 1.f);
    }
}


// ---------------------------------------------------------------------------------------------
// Intersection (analytic mode only as triangles use OptiX's built-in intersection)
// ---------------------------------------------------------------------------------------------

extern "C" __global__ void __intersection__shape()
{
    // OptiX has already applied the instance's inverse transform
    // so this is the object-space ray
    // The direction isn't renormalized, so t is the same as along the world ray
    const float3 p = optixGetObjectRayOrigin();
    const float3 d = optixGetObjectRayDirection();

    shapemath::Closest c(optixGetRayTmin());

    sdf::MarchSettings ms;
    ms.maxSteps = params.marchSteps;

    shapemath::intersectObject(hitShape().type, p, d, c, ms);

    if (c.found() && c.t <= optixGetRayTmax())
    {
        // Attributes: the object-space (unnormalized) normal, read back by hitWorldNormal()
        optixReportIntersection(c.t, 0,
                                __float_as_uint(c.n.x), __float_as_uint(c.n.y), __float_as_uint(c.n.z));
    }
}

// ---------------------------------------------------------------------------------------------
// Hits and Misses
// ---------------------------------------------------------------------------------------------

extern "C" __global__ void __closesthit__radiance()
{
    // Computing the hit point t = origin + direction * t
    float3 hitPoint = optixGetWorldRayOrigin() + optixGetWorldRayDirection() * optixGetRayTmax();

    // Normal
    float3 normal = hitWorldNormal();
    // Direction from surface to camera
    float3 vecToCamera = -1.f * optixGetWorldRayDirection();

    // Occlusion lambda for shadows
    auto occlusion = [](float3 origin, float3 dir, float maxDist) {
        // if the .ini doesn't have shadows
        if (!params.enableShadows)
            return false;

        unsigned int occluded = 0;            // 0 = clear, 1 = blocked (set by __closesthit__shadow)
        optixTrace(params.traversable,
                   origin, dir,
                   0,                     // We are anyways handling self shadowing in the phong func
                   maxDist,
                   0.f,
                   OptixVisibilityMask(255),
                   OPTIX_RAY_FLAG_TERMINATE_ON_FIRST_HIT,
                   RAY_TYPE_SHADOW,           // SBT offset
                   RAY_TYPE_COUNT,            // SBT stride
                   RAY_TYPE_SHADOW,           // miss index
                   occluded);                 // This becomes the 0th Payload (everything after miss index is a payload)

        return occluded != 0;
    };

    // Material (a copy, so the Mandelbulb can tint it below)
    GPUMaterial material = hitShape().material;

    // Mandelbulb: procedural colour from the orbit trap at the object-space hit point
    // (Stephen's Mandelbulb::getColorAt; like his lightmodel it scales ambient and diffuse)
    if (hitShape().type == SHAPE_MANDELBULB)
    {
        const float3 trapColor = sdf::mandelbulbColorAt(optixTransformPointFromWorldToObjectSpace(hitPoint));
        material.cAmbient = material.cAmbient * trapColor;
        material.cDiffuse = material.cDiffuse * trapColor;
    }

    // Untextured: use the material's own diffuse, so phong()'s blend leaves the colour unchanged
    float3 textureColor = params.globalData.kd * material.cDiffuse;
    if (params.enableTextureMap && material.textureIndex >= 0 && material.textureIndex < params.numTextures)
    {
        float2 uv;
        if (const GPUMesh* mesh = hitMesh())
        {
            // OBJ mesh: the file's texture coordinates
            uv = hitMeshUV(*mesh);
        }
        else
        {
            // uv comes from the OBJECT-space hit point (the unit shape), so it follows the CTM.
            // optixGetObjectRay* is only legal in intersection/any-hit, so transform the world point instead
            const float3 objectHit = optixTransformPointFromWorldToObjectSpace(hitPoint);
            uv = shapemath::surfaceUV(hitShape().type, objectHit);
        }
        // Filtering is hardware bilinear
        const float4 texel = sampleTexture(material, uv);
        textureColor = make_float3(texel.x, texel.y, texel.z);
    }

    // Random stream for area-light sampling: per pixel, frame and hit point
    // (the hit point stands in for the supersample index, which closest-hit doesn't know)
    const uint3 launchIdx = optixGetLaunchIndex();
    rng::Rng areaRng = rng::makeRng(launchIdx.x + launchIdx.y * params.frame.size.x,
                                    params.frame.frameID,
                                    rng::hashFloat3(hitPoint) ^ optixGetRemainingTraceDepth());

    // Phong
    float3 color = lighting::phong(hitPoint, normal, vecToCamera,
                    material, params.globalData,
                    params.lights, params.numLights,
                    occlusion, textureColor,
                    &areaRng, params.areaLightSamples);

    // Reflections
    const float3 reflectance = material.cReflective;
    if (params.enableReflection &&
        (reflectance.x != 0.f || reflectance.y != 0.f || reflectance.z != 0.f) &&
        optixGetRemainingTraceDepth() > 1 &&
        MAX_TRACE_DEPTH - optixGetRemainingTraceDepth() - 1 < params.maxRecursiveDepth)
    {
        // The payload: r,g,b as raw bits
        unsigned int p0 = 0, p1 = 0, p2 = 0, p3 = 0;

        optixTrace(params.traversable,
                   hitPoint, reflect(optixGetWorldRayDirection(), normal),
                   rt::RAY_OFFSET, 1e20f, 0.f,
                   OptixVisibilityMask(255),
                   OPTIX_RAY_FLAG_NONE,   // any-hit only runs on alpha-cutout meshes (per-GAS flag)
                   RAY_TYPE_RADIANCE,           // SBT offset
                   RAY_TYPE_COUNT,              // SBT stride
                   RAY_TYPE_RADIANCE,           // miss index
                   p0, p1, p2, p3);

        // The colour the reflected ray brought back
        float3 reflect_color = make_float3(__uint_as_float(p0), __uint_as_float(p1), __uint_as_float(p2));

        // Also need to multiply by the materials cReflective and global ks
        color += params.globalData.ks * reflectance * reflect_color;
    }

    optixSetPayload_3(__float_as_uint(optixGetRayTmax()));
    setPayloadColor(color);
}

// OBJ meshes with a texture: treat texels with alpha < 0.5 as holes (leaf cutouts).
// Runs for camera, reflection and shadow rays, so leaves also cast leaf-shaped shadows.
// Independent of Feature/texture: the cutout is part of the shape.
extern "C" __global__ void __anyhit__alpha()
{
    const GPUMesh* mesh = hitMesh();
    const GPUMaterial& material = hitShape().material;
    if (!mesh || !mesh->alphaCutout || !mesh->uvs ||
        material.textureIndex < 0 || material.textureIndex >= params.numTextures)
        return;

    if (sampleTexture(material, hitMeshUV(*mesh)).w < 0.5f)
        optixIgnoreIntersection();
}

extern "C" __global__ void __closesthit__shadow()
{
    optixSetPayload_0(1); // 0 is clear, 1 is blocked
}

extern "C" __global__ void __miss__radiance()
{
    optixSetPayload_3(__float_as_uint(1e30f));
    setPayloadColor(make_float3(0.f, 0.f, 0.f));   // background
}

extern "C" __global__ void __miss__shadow()
{
    // Nothing in the way: the payload keeps its initial 0 (clear)
}
