// I have adapted the class from Ingo Wald's boilerplate
// OptiX course:
// https://github.com/ingowald/optix7course

#include "optixrenderer.h"
#include <optix_stubs.h>
#include <optix_stack_size.h>
#include <iostream>
#include <fstream>
#include <iterator>
// Defines the OptiX function table. Must be included in exactly one .cpp file
#include <optix_function_table_definition.h>

#include <glm/glm.hpp>
#include <cstring>
#include <map>
#include <QImage>
#include "scene/sceneconvert.h"
#include "tessellation/shape.h"

// Implemented in finalcolor.cu (as a CUDA kernel can't live in a .cpp compiled by MSVC)
void launchFinalPixelColors(const float4* accum, uint32_t* out, int2 size, int numFrames, cudaStream_t stream);

namespace
{
    // Entry-point names in programs.cu. Matching the extern "C" __global__ functions there
    const char* RAYGEN_NAME                       = "__raygen__renderFrame";
    const char* MISS_NAMES[RAY_TYPE_COUNT]        = {"__miss__radiance", "__miss__shadow"};
    const char* CLOSESTHIT_NAMES[RAY_TYPE_COUNT]  = {"__closesthit__radiance", "__closesthit__shadow"};
    const char* INTERSECTION_NAME                 = "__intersection__shape";
    const char* ANYHIT_ALPHA_NAME                 = "__anyhit__alpha";   // OBJ meshes: texture alpha cutout

    // An SBT record: OptiX's opaque header followed by our own per-record data
    template <typename T>
    struct alignas(OPTIX_SBT_RECORD_ALIGNMENT) SbtRecord
    {
        char header[OPTIX_SBT_RECORD_HEADER_SIZE];
        T data;
    };
    struct EmptyData {};   // nothing per record yet: per-shape data lives in LaunchParams::shapes
    using RaygenRecord   = SbtRecord<EmptyData>;
    using MissRecord     = SbtRecord<EmptyData>;
    using HitgroupRecord = SbtRecord<EmptyData>;

    void contextLogCallback(unsigned int level, const char* tag, const char* message, void*)
    {
        std::cerr << "[OptiX " << level << "][" << tag << "] " << message << "\n";
    }

    std::vector<char> readFile(const std::string& path)
    {
        std::ifstream f(path, std::ios::binary);
        if (!f)
            throw std::runtime_error("Could not open OptiX module file: " + path);
        return std::vector<char>(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    }

    // Logs returned by OptiX create calls (warnings, compile info)
    void printLog(const char* log, size_t logSize)
    {
        if (logSize > 1)
            std::cout << log << std::endl;
    }

    // ShapeType -> PrimitiveType, for the tessellation's Shape::create()
    PrimitiveType toPrimitiveType(int shapeType)
    {
        switch (shapeType)
        {
        case SHAPE_CUBE:     return PrimitiveType::PRIMITIVE_CUBE;
        case SHAPE_CONE:     return PrimitiveType::PRIMITIVE_CONE;
        case SHAPE_CYLINDER: return PrimitiveType::PRIMITIVE_CYLINDER;
        case SHAPE_MANDELBULB: return PrimitiveType::PRIMITIVE_MANDELBULB;
        case SHAPE_MENGERSPONGE: return PrimitiveType::PRIMITIVE_MENGERSPONGE;
        default:             return PrimitiveType::PRIMITIVE_SPHERE;
        }
    }
}

// =====================================================================
// Public interface
// =====================================================================

OptixRenderer::OptixRenderer(const std::string& modulePath, const RenderData& scene,
                             const GeometryOptions& geometry)
    : modulePath(modulePath), geometry(geometry)
{
    // 1-2. CUDA + OptiX + context
    initOptix();
    createContext();

    // 3. Module (the compiled programs.cu at modulePath)
    createModule();

    // 4. Program groups
    createRaygenPrograms();
    createMissPrograms();
    createHitgroupPrograms();

    // 5. Pipeline
    createPipeline();

    // 6. Scene data on the GPU
    uploadScene(scene);
    launchParams.traversable = buildAccel();
    createTextures();

    // 7. Shader Binding Table
    buildSBT();

    // Per-frame buffers
    launchParamsBuffer.alloc(sizeof(LaunchParams));
}

OptixRenderer::~OptixRenderer()
{
    if (pipeline)
        optixPipelineDestroy(pipeline);

    for (OptixProgramGroup pg : raygenPGs)
        optixProgramGroupDestroy(pg);
    for (OptixProgramGroup pg : missPGs)
        optixProgramGroupDestroy(pg);
    for (OptixProgramGroup pg : hitgroupPGs)
        optixProgramGroupDestroy(pg);

    if (module)
        optixModuleDestroy(module);
    if (optixContext)
        optixDeviceContextDestroy(optixContext);
    for (cudaTextureObject_t tex : textureObjects)
        cudaDestroyTextureObject(tex);
    for (cudaArray_t array : textureArrays)
        cudaFreeArray(array);

    if (stream)
        cudaStreamDestroy(stream);
    // CUDABuffers free themselves
}

void OptixRenderer::resize(const int2& newSize)
{
    if (newSize.x <= 0 || newSize.y <= 0)
        return;

    const size_t numPixels = static_cast<size_t>(newSize.x) * newSize.y;
    fbColor.resize(numPixels * sizeof(float4));
    finalColorBuffer.resize(numPixels * sizeof(uint32_t));

    launchParams.frame.colorBuffer = fbColor.as<float4>();
    launchParams.frame.size        = newSize;
    launchParams.frame.frameID     = 0;   // old samples are for the old size
}

void OptixRenderer::setCamera(const CameraView& camera, bool continuous)
{
    // Same basis as Camera::computeView in Project 2 (w points backwards, away from `at`)
    const glm::vec3 from(camera.from.x, camera.from.y, camera.from.z);
    const glm::vec3 at(camera.at.x, camera.at.y, camera.at.z);
    const glm::vec3 up(camera.up.x, camera.up.y, camera.up.z);

    const glm::vec3 w = -glm::normalize(at - from);
    glm::vec3 v = glm::normalize(up - glm::dot(up, w) * w);
    if (continuous)
    {
        // Don't let v swing to the other side between frames of the same path
        const glm::vec3 prevV(launchParams.camera.v.x, launchParams.camera.v.y, launchParams.camera.v.z);
        if (glm::dot(v, prevV) < 0.f) v = -v;
    }
    const glm::vec3 u = glm::cross(v, w);

    // heightAngle keeps the scene file's values (set in uploadScene)
    launchParams.camera.position = camera.from;
    launchParams.camera.u        = sceneconvert::toFloat3(u);
    launchParams.camera.v        = sceneconvert::toFloat3(v);
    launchParams.camera.w        = sceneconvert::toFloat3(w);

    launchParams.frame.frameID = 0;   // new view: restart accumulation
}

void OptixRenderer::render()
{
    if (launchParams.frame.size.x == 0)
        return;   // resize() hasn't been called yet

    launchParams.enableShadows      = features.enableShadows;
    launchParams.enableReflection   = features.enableReflection;
    launchParams.enableRefraction   = features.enableRefraction;
    launchParams.enableTextureMap   = features.enableTextureMap;
    launchParams.samplesPerPixel    = features.samplesPerPixel;
    launchParams.superSamplePattern = features.superSamplePattern;
    launchParams.maxRecursiveDepth  = features.maxRecursiveDepth;
    launchParams.onlyRenderNormals  = features.onlyRenderNormals;
    launchParams.areaLightSamples   = features.areaLightSamples;
    launchParams.marchSteps         = features.marchSteps > 0 ? features.marchSteps : 256;
    launchParams.volumeShadows      = features.volumeShadows ? 1 : 0;

    launchParamsBuffer.upload(&launchParams, 1);

    OPTIX_CHECK(optixLaunch(pipeline, stream,
                            launchParamsBuffer.devicePtr(), launchParamsBuffer.size(),
                            &sbt,
                            launchParams.frame.size.x, launchParams.frame.size.y, 1));

    computeFinalPixelColors();

    // Wait for the GPU and surface any error from the launch or the kernel
    CUDA_SYNC_CHECK();

    ++launchParams.frame.frameID;
}

void OptixRenderer::downloadPixels(uint32_t h_pixels[])
{
    const size_t numPixels = static_cast<size_t>(launchParams.frame.size.x) * launchParams.frame.size.y;
    finalColorBuffer.download(h_pixels, numPixels);
}

// =====================================================================
// 1. Initialize CUDA + OptiX
// =====================================================================

void OptixRenderer::initOptix()
{
    // Any CUDA runtime call creates the CUDA context and cudaFree(0) is the usual no-op for it
    cudaFree(0);

    int numDevices;
    cudaGetDeviceCount(&numDevices);
    if (numDevices == 0)
        throw std::runtime_error("No CUDA capable devices found!");

    std::cout << "Found " << numDevices << " CUDA devices" << std::endl;

    OPTIX_CHECK( optixInit() );
    std::cout << "Successfully initialized optix..." << std::endl;
}

// =====================================================================
// 2. Device context
// =====================================================================

void OptixRenderer::createContext()
{
    const int deviceID = 0;
    CUDA_CHECK(cudaSetDevice(deviceID));
    CUDA_CHECK(cudaStreamCreate(&stream));

    CUDA_CHECK(cudaGetDeviceProperties(&deviceProps, deviceID));
    std::cout << "Running on device: " << deviceProps.name << std::endl;

    OptixDeviceContextOptions options = {};
    options.logCallbackFunction = &contextLogCallback;
    options.logCallbackLevel    = 3;   // 1 = fatal, 2 = error, 3 = warning, 4 = print (compile stats)
#ifndef NDEBUG
    // Extra checks in Debug builds (slower)
    options.validationMode = OPTIX_DEVICE_CONTEXT_VALIDATION_MODE_ALL;
#endif

    // A null CUDA context = use the one that is current on this thread
    OPTIX_CHECK(optixDeviceContextCreate(nullptr, &options, &optixContext));
}

// =====================================================================
// 3. Module
// =====================================================================

void OptixRenderer::createModule()
{
    moduleCompileOptions.maxRegisterCount = OPTIX_COMPILE_DEFAULT_MAX_REGISTER_COUNT;
#ifndef NDEBUG
    moduleCompileOptions.optLevel   = OPTIX_COMPILE_OPTIMIZATION_LEVEL_0;
    moduleCompileOptions.debugLevel = OPTIX_COMPILE_DEBUG_LEVEL_MINIMAL;
#else
    moduleCompileOptions.optLevel   = OPTIX_COMPILE_OPTIMIZATION_DEFAULT;
    moduleCompileOptions.debugLevel = OPTIX_COMPILE_DEBUG_LEVEL_NONE;
#endif

    // Shared by every module and the pipeline, so it must be set before both
    pipelineCompileOptions.usesMotionBlur        = false;
    // IAS (one instance per shape) -> GAS (one per shape type), in both geometry modes
    pipelineCompileOptions.traversableGraphFlags = OPTIX_TRAVERSABLE_GRAPH_FLAG_ALLOW_SINGLE_LEVEL_INSTANCING;
    pipelineCompileOptions.numPayloadValues      = 4;   // 32-bit slots carried by a ray (e.g. a float3 color)
    pipelineCompileOptions.numAttributeValues    = 3;   // 32-bit slots from intersection -> closest-hit (e.g. a normal)
    pipelineCompileOptions.exceptionFlags        = OPTIX_EXCEPTION_FLAG_NONE;
    pipelineCompileOptions.pipelineLaunchParamsVariableName = "params";   // the __constant__ in programs.cu
    // Analytic shapes (custom primitives) and tessellated shapes (triangles)
    pipelineCompileOptions.usesPrimitiveTypeFlags = OPTIX_PRIMITIVE_TYPE_FLAGS_CUSTOM | OPTIX_PRIMITIVE_TYPE_FLAGS_TRIANGLE;

    const std::vector<char> code = readFile(modulePath);

    char log[2048];
    size_t logSize = sizeof(log);
    OPTIX_CHECK(optixModuleCreate(optixContext, &moduleCompileOptions, &pipelineCompileOptions,
                                  code.data(), code.size(), log, &logSize, &module));
    printLog(log, logSize);
}

// =====================================================================
// 4. Program groups
// =====================================================================

void OptixRenderer::createRaygenPrograms()
{
    OptixProgramGroupOptions pgOptions = {};
    OptixProgramGroupDesc desc = {};
    desc.kind                     = OPTIX_PROGRAM_GROUP_KIND_RAYGEN;
    desc.raygen.module            = module;
    desc.raygen.entryFunctionName = RAYGEN_NAME;

    raygenPGs.resize(1);
    char log[2048];
    size_t logSize = sizeof(log);
    OPTIX_CHECK(optixProgramGroupCreate(optixContext, &desc, 1, &pgOptions, log, &logSize, &raygenPGs[0]));
    printLog(log, logSize);
}

void OptixRenderer::createMissPrograms()
{
    OptixProgramGroupOptions pgOptions = {};
    missPGs.resize(RAY_TYPE_COUNT);

    for (int rayType = 0; rayType < RAY_TYPE_COUNT; ++rayType)
    {
        OptixProgramGroupDesc desc = {};
        desc.kind                   = OPTIX_PROGRAM_GROUP_KIND_MISS;
        desc.miss.module            = module;
        desc.miss.entryFunctionName = MISS_NAMES[rayType];

        char log[2048];
        size_t logSize = sizeof(log);
        OPTIX_CHECK(optixProgramGroupCreate(optixContext, &desc, 1, &pgOptions, log, &logSize, &missPGs[rayType]));
        printLog(log, logSize);
    }
}

void OptixRenderer::createHitgroupPrograms()
{
    OptixProgramGroupOptions pgOptions = {};
    hitgroupPGs.resize(GEOMETRY_KIND_COUNT * RAY_TYPE_COUNT);

    // Index kind * RAY_TYPE_COUNT + rayType, matching the instances' sbtOffset (kind * RAY_TYPE_COUNT)
    for (int kind = 0; kind < GEOMETRY_KIND_COUNT; ++kind)
    {
        for (int rayType = 0; rayType < RAY_TYPE_COUNT; ++rayType)
        {
            OptixProgramGroupDesc desc = {};
            desc.kind                         = OPTIX_PROGRAM_GROUP_KIND_HITGROUP;
            desc.hitgroup.moduleCH            = module;
            desc.hitgroup.entryFunctionNameCH = CLOSESTHIT_NAMES[rayType];   // shared by both kinds
            // Custom primitives need our intersection program; built-in triangles leave it null
            if (kind == GEOMETRY_ANALYTIC)
            {
                desc.hitgroup.moduleIS            = module;
                desc.hitgroup.entryFunctionNameIS = INTERSECTION_NAME;
            }
            // OBJ meshes: any-hit discards transparent texels (leaf cutouts) for both ray types,
            // so leaves look and shadow like leaves. Only runs on GASes built without
            // OPTIX_GEOMETRY_FLAG_DISABLE_ANYHIT. The other kinds have no any-hit program.
            if (kind == GEOMETRY_MESH)
            {
                desc.hitgroup.moduleAH            = module;
                desc.hitgroup.entryFunctionNameAH = ANYHIT_ALPHA_NAME;
            }

            char log[2048];
            size_t logSize = sizeof(log);
            OPTIX_CHECK(optixProgramGroupCreate(optixContext, &desc, 1, &pgOptions, log, &logSize,
                                                &hitgroupPGs[kind * RAY_TYPE_COUNT + rayType]));
            printLog(log, logSize);
        }
    }
}

// =====================================================================
// 5. Pipeline
// =====================================================================

void OptixRenderer::createPipeline()
{
    std::vector<OptixProgramGroup> programGroups;
    programGroups.insert(programGroups.end(), raygenPGs.begin(), raygenPGs.end());
    programGroups.insert(programGroups.end(), missPGs.begin(), missPGs.end());
    programGroups.insert(programGroups.end(), hitgroupPGs.begin(), hitgroupPGs.end());

    pipelineLinkOptions.maxTraceDepth = MAX_TRACE_DEPTH;

    char log[2048];
    size_t logSize = sizeof(log);
    OPTIX_CHECK(optixPipelineCreate(optixContext, &pipelineCompileOptions, &pipelineLinkOptions,
                                    programGroups.data(), static_cast<unsigned int>(programGroups.size()),
                                    log, &logSize, &pipeline));
    printLog(log, logSize);

    // Stack sizes: add up what every program needs, then size for the trace depth
    OptixStackSizes stackSizes = {};
    for (OptixProgramGroup pg : programGroups)
        OPTIX_CHECK(optixUtilAccumulateStackSizes(pg, &stackSizes, pipeline));

    unsigned int directCallableFromTraversal, directCallableFromState, continuation;
    OPTIX_CHECK(optixUtilComputeStackSizes(&stackSizes, MAX_TRACE_DEPTH,
                                           0, 0,   // no continuation / direct callables
                                           &directCallableFromTraversal, &directCallableFromState,
                                           &continuation));
    OPTIX_CHECK(optixPipelineSetStackSize(pipeline,
                                          directCallableFromTraversal, directCallableFromState, continuation,
                                          2));   // max traversable graph depth: IAS -> GAS
}

// =====================================================================
// 6. Scene data on the GPU
// =====================================================================

void OptixRenderer::uploadScene(const RenderData& scene)
{
    // Kept on the CPU too: buildAccel() makes one instance per shape from it
    std::vector<GPUShape>& shapes = hostShapes;
    shapes.clear();
    shapeTextureFiles.clear();
    hostObjMeshes.clear();

    // OBJ file -> index into hostObjMeshes, so a mesh used by several shapes is loaded once
    std::map<std::string, int> meshIndexOfFile;

    for (const RenderShapeData& s : scene.shapes)
    {
        GPUShape g = {};
        g.meshIndex = -1;
        if (s.primitive.type == PrimitiveType::PRIMITIVE_MESH)
        {
            const std::string& file = s.primitive.meshfile;
            auto found = meshIndexOfFile.find(file);
            if (found == meshIndexOfFile.end())
            {
                ObjMesh mesh;
                std::string error;
                if (!loadObj(file, mesh, error))
                {
                    std::cerr << "Warning: could not load mesh (" << error << "), shape skipped" << std::endl;
                    meshIndexOfFile[file] = -1;
                    continue;
                }
                std::cout << "Loaded mesh \"" << file << "\": " << mesh.numTriangles << " triangles"
                          << (mesh.uvs.empty() ? "" : ", with uvs") << std::endl;
                found = meshIndexOfFile.emplace(file, static_cast<int>(hostObjMeshes.size())).first;
                hostObjMeshes.push_back(std::move(mesh));
            }
            if (found->second < 0)
                continue;   // failed to load earlier
            g.type      = SHAPE_MESH;
            g.meshIndex = found->second;
        }
        else if (!sceneconvert::toShapeType(s.primitive.type, g.type))
            continue;
        g.objectToWorld = sceneconvert::toMat3x4(s.ctm);
        g.material      = sceneconvert::toMaterial(s.primitive.material);
        shapes.push_back(g);

        // Remembered so createTextures() can load it and set material.textureIndex
        const SceneFileMap& tex = s.primitive.material.textureMap;
        shapeTextureFiles.push_back(tex.isUsed ? tex.filename : std::string());
    }

    // Volumetrics
    std::vector<GPUVolume> volumes;
    for (const RenderVolumeData& v : scene.volumes)
        volumes.push_back(sceneconvert::toVolume(v));

    std::vector<GPULight> lights;
    for (const SceneLightData& l : scene.lights)
        lights.push_back(sceneconvert::toLight(l));

    // Go to the GPU
    shapesBuffer.allocAndUpload(shapes);
    lightsBuffer.allocAndUpload(lights);

    volumesBuffer.allocAndUpload(volumes);

    // Update launch params on the CPU
    launchParams.shapes     = shapesBuffer.as<GPUShape>();
    launchParams.numShapes  = static_cast<int>(shapes.size());
    launchParams.lights     = lightsBuffer.as<GPULight>();
    launchParams.numLights  = static_cast<int>(lights.size());
    launchParams.globalData = sceneconvert::toGlobalData(scene.globalData);
    launchParams.camera     = sceneconvert::toCamera(scene.cameraData);   // setCamera() can override the view later

    launchParams.volumes    = volumesBuffer.as<GPUVolume>();
    launchParams.numVolumes = static_cast<int>(volumes.size());
}

OptixTraversableHandle OptixRenderer::buildAccel()
{
    for (const float*& mesh : launchParams.meshes)
        mesh = nullptr;

    if (hostShapes.empty())
        return 0;   // a null handle: every ray misses

    // Bottom level: one GAS per unit shape type, plus one per OBJ mesh
    OptixTraversableHandle shapeGAS[SHAPE_TYPE_COUNT] = {};
    buildShapeGASes(shapeGAS);

    std::vector<OptixTraversableHandle> meshGAS;
    buildObjMeshGASes(meshGAS);

    // Top level: one instance per scene shape, pointing at its type's GAS
    const int kind = geometry.tessellate ? GEOMETRY_TRIANGLES : GEOMETRY_ANALYTIC;

    std::vector<OptixInstance> instances(hostShapes.size());
    for (size_t i = 0; i < hostShapes.size(); ++i)
    {
        OptixInstance& inst = instances[i];
        inst = {};
        // OptixInstance::transform is a row-major 3x4 object-to-world matrix, the same layout as Mat3x4
        std::memcpy(inst.transform, &hostShapes[i].objectToWorld, sizeof(inst.transform));
        inst.instanceId        = static_cast<unsigned int>(i);          // optixGetInstanceId() -> params.shapes[i]

        if (hostShapes[i].type == SHAPE_MESH)
        {
            inst.sbtOffset         = GEOMETRY_MESH * RAY_TYPE_COUNT;
            inst.traversableHandle = meshGAS[hostShapes[i].meshIndex];
        }
        else
        {
            if (hostShapes[i].type == SHAPE_MANDELBULB || hostShapes[i].type == SHAPE_MENGERSPONGE)
                inst.sbtOffset = GEOMETRY_ANALYTIC * RAY_TYPE_COUNT;   // SDFs are never tessellated
            else
                inst.sbtOffset = kind * RAY_TYPE_COUNT;                 // this kind's hitgroup records
            inst.traversableHandle = shapeGAS[hostShapes[i].type];
        }

        inst.visibilityMask    = 255;
        inst.flags             = OPTIX_INSTANCE_FLAG_NONE;
    }

    CUDABuffer instanceBuffer;   // only needed during the build
    instanceBuffer.allocAndUpload(instances);

    OptixBuildInput input = {};
    input.type = OPTIX_BUILD_INPUT_TYPE_INSTANCES;
    input.instanceArray.instances    = instanceBuffer.devicePtr();
    input.instanceArray.numInstances = static_cast<unsigned int>(instances.size());

    return buildAS(input, asBuffer);
}

void OptixRenderer::buildShapeGASes(OptixTraversableHandle handles[SHAPE_TYPE_COUNT])
{
    // One flag per SBT record used by a build input; each GAS uses 1 record
    const uint32_t geometryFlags[1] = {OPTIX_GEOMETRY_FLAG_DISABLE_ANYHIT};

    for (int type = 0; type < SHAPE_TYPE_COUNT; ++type)
    {
        OptixBuildInput input = {};

        if (!geometry.tessellate || type == SHAPE_MANDELBULB || type == SHAPE_MENGERSPONGE)
        {
            // Analytic: one AABB around the unit primitive in object space ([-0.5, 0.5]^3).
            // The instance transform places it in the world; __intersection__shape does the rest.
            const OptixAabb unitBox = {-0.5f, -0.5f, -0.5f, 0.5f, 0.5f, 0.5f};
            CUDABuffer aabbBuffer;
            aabbBuffer.allocAndUpload(unitBox);
            CUdeviceptr aabbPtr = aabbBuffer.devicePtr();

            input.type = OPTIX_BUILD_INPUT_TYPE_CUSTOM_PRIMITIVES;
            input.customPrimitiveArray.aabbBuffers   = &aabbPtr;
            input.customPrimitiveArray.numPrimitives = 1;
            input.customPrimitiveArray.flags         = geometryFlags;
            input.customPrimitiveArray.numSbtRecords = 1;

            handles[type] = buildAS(input, gasBuffers[type]);   // waits, so aabbBuffer can go
        }
        else
        {
            // Tessellated: Project 5's triangles, [pos.xyz, normal.xyz] per vertex, no index buffer.
            // Kept on the GPU after the build: closest-hit reads the normals (LaunchParams::meshes).
            const std::vector<float> data =
                Shape::create(toPrimitiveType(type))->generate(geometry.param1, geometry.param2);
            meshBuffers[type].allocAndUpload(data);
            CUdeviceptr vertexPtr = meshBuffers[type].devicePtr();

            input.type = OPTIX_BUILD_INPUT_TYPE_TRIANGLES;
            input.triangleArray.vertexFormat        = OPTIX_VERTEX_FORMAT_FLOAT3;
            input.triangleArray.vertexStrideInBytes = Shape::FLOATS_PER_VERTEX * sizeof(float);   // skip the normal
            input.triangleArray.numVertices         = static_cast<unsigned int>(data.size() / Shape::FLOATS_PER_VERTEX);
            input.triangleArray.vertexBuffers       = &vertexPtr;
            input.triangleArray.flags               = geometryFlags;
            input.triangleArray.numSbtRecords       = 1;

            handles[type] = buildAS(input, gasBuffers[type]);
            launchParams.meshes[type] = meshBuffers[type].as<float>();
        }
    }
}

void OptixRenderer::buildObjMeshGASes(std::vector<OptixTraversableHandle>& handles)
{
    handles.assign(hostObjMeshes.size(), 0);
    objMeshGAS.clear();
    objMeshNormals.clear();
    objMeshUVs.clear();

    // A mesh needs the alpha test when it has uvs and some shape using it has a texture
    std::vector<bool> textured(hostObjMeshes.size(), false);
    for (size_t s = 0; s < hostShapes.size(); ++s)
        if (hostShapes[s].type == SHAPE_MESH && !shapeTextureFiles[s].empty())
            textured[hostShapes[s].meshIndex] = true;

    std::vector<GPUMesh> gpuMeshes;
    for (size_t i = 0; i < hostObjMeshes.size(); ++i)
    {
        const ObjMesh& mesh = hostObjMeshes[i];
        const bool cutout = textured[i] && !mesh.uvs.empty();

        // Positions are only needed for the build (the GAS keeps its own copy)
        CUDABuffer positions;
        positions.allocAndUpload(mesh.positions);
        CUdeviceptr vertexPtr = positions.devicePtr();

        // Without the alpha test, skip any-hit entirely (as for the other shapes)
        const uint32_t geometryFlags[1] = {static_cast<uint32_t>(cutout ? OPTIX_GEOMETRY_FLAG_NONE : OPTIX_GEOMETRY_FLAG_DISABLE_ANYHIT)};

        OptixBuildInput input = {};
        input.type = OPTIX_BUILD_INPUT_TYPE_TRIANGLES;
        input.triangleArray.vertexFormat        = OPTIX_VERTEX_FORMAT_FLOAT3;
        input.triangleArray.vertexStrideInBytes = 3 * sizeof(float);
        input.triangleArray.numVertices         = static_cast<unsigned int>(mesh.positions.size() / 3);
        input.triangleArray.vertexBuffers       = &vertexPtr;
        input.triangleArray.flags               = geometryFlags;
        input.triangleArray.numSbtRecords       = 1;

        objMeshGAS.push_back(std::make_unique<CUDABuffer>());
        handles[i] = buildAS(input, *objMeshGAS.back());   // waits, so `positions` can go

        // Kept for the hit programs
        objMeshNormals.push_back(std::make_unique<CUDABuffer>());
        objMeshNormals.back()->allocAndUpload(mesh.normals);
        objMeshUVs.push_back(std::make_unique<CUDABuffer>());
        if (!mesh.uvs.empty())
            objMeshUVs.back()->allocAndUpload(mesh.uvs);

        GPUMesh g = {};
        g.normals      = objMeshNormals.back()->as<float3>();
        g.uvs          = mesh.uvs.empty() ? nullptr : objMeshUVs.back()->as<float2>();
        g.numTriangles = static_cast<int>(mesh.numTriangles);
        g.alphaCutout  = cutout ? 1 : 0;
        gpuMeshes.push_back(g);
    }

    if (gpuMeshes.empty())
    {
        launchParams.objMeshes    = nullptr;
        launchParams.numObjMeshes = 0;
    }
    else
    {
        objMeshesBuffer.allocAndUpload(gpuMeshes);
        launchParams.objMeshes    = objMeshesBuffer.as<GPUMesh>();
        launchParams.numObjMeshes = static_cast<int>(gpuMeshes.size());
    }

    // The GASes and the buffers above hold everything now
    hostObjMeshes.clear();
    hostObjMeshes.shrink_to_fit();
}

OptixTraversableHandle OptixRenderer::buildAS(const OptixBuildInput& input, CUDABuffer& output)
{
    OptixAccelBuildOptions accelOptions = {};
    accelOptions.buildFlags = OPTIX_BUILD_FLAG_PREFER_FAST_TRACE;   // add ALLOW_COMPACTION to compact it later
    accelOptions.operation  = OPTIX_BUILD_OPERATION_BUILD;

    // Ask OptiX how much memory the build needs
    OptixAccelBufferSizes bufferSizes = {};
    OPTIX_CHECK(optixAccelComputeMemoryUsage(optixContext, &accelOptions, &input, 1, &bufferSizes));

    CUDABuffer tempBuffer;
    tempBuffer.alloc(bufferSizes.tempSizeInBytes);
    output.alloc(bufferSizes.outputSizeInBytes);

    OptixTraversableHandle handle = 0;
    OPTIX_CHECK(optixAccelBuild(optixContext, stream, &accelOptions, &input, 1,
                                tempBuffer.devicePtr(), tempBuffer.size(),
                                output.devicePtr(), output.size(),
                                &handle, nullptr, 0));

    // Wait so tempBuffer (and the caller's input buffers) can be freed when they go out of scope
    CUDA_CHECK(cudaStreamSynchronize(stream));
    return handle;
}

void OptixRenderer::createTextures()
{
    // Each distinct image file is loaded once; shapes that share a file share its texture
    std::map<std::string, int> indexOfFile;

    for (size_t s = 0; s < hostShapes.size(); ++s)
    {
        const std::string& file = shapeTextureFiles[s];
        if (file.empty())
            continue;

        auto found = indexOfFile.find(file);
        if (found != indexOfFile.end())
        {
            hostShapes[s].material.textureIndex = found->second;
            continue;
        }

        // Load with Qt and force 4 bytes per pixel, r g b a in memory (same layout as uchar4)
        QImage image(QString::fromStdString(file));
        if (image.isNull())
        {
            std::cerr << "Warning: could not load texture \"" << file << "\", shape left untextured" << std::endl;
            indexOfFile[file] = -1;
            continue;
        }
        image = image.convertToFormat(QImage::Format_RGBA8888);
        const int w = image.width();
        const int h = image.height();

        // 1. A CUDA array: GPU memory laid out for the texture hardware
        cudaChannelFormatDesc channel = cudaCreateChannelDesc<uchar4>();
        cudaArray_t array = nullptr;
        CUDA_CHECK(cudaMallocArray(&array, &channel, w, h));
        // Row by row, since QImage rows may be padded (bytesPerLine >= w * 4)
        CUDA_CHECK(cudaMemcpy2DToArray(array, 0, 0, image.constBits(), image.bytesPerLine(),
                                       w * sizeof(uchar4), h, cudaMemcpyHostToDevice));

        // 2. How to read it
        cudaResourceDesc res = {};
        res.resType         = cudaResourceTypeArray;
        res.res.array.array = array;

        cudaTextureDesc desc = {};
        desc.addressMode[0]   = cudaAddressModeWrap;            // repeat > 1 tiles the image
        desc.addressMode[1]   = cudaAddressModeWrap;
        desc.filterMode       = cudaFilterModeLinear;           // hardware bilinear filtering
        desc.readMode         = cudaReadModeNormalizedFloat;    // bytes 0..255 -> floats 0..1
        desc.normalizedCoords = 1;                              // look up with uv in [0, 1]
        desc.sRGB             = 0;                              // no gamma, same as Project 2

        cudaTextureObject_t texObj = 0;
        CUDA_CHECK(cudaCreateTextureObject(&texObj, &res, &desc, nullptr));

        const int index = static_cast<int>(textureObjects.size());
        textureArrays.push_back(array);
        textureObjects.push_back(texObj);
        indexOfFile[file] = index;
        hostShapes[s].material.textureIndex = index;
    }

    // The handles go into a device array that LaunchParams::textures points at
    texturesBuffer.allocAndUpload(textureObjects);
    launchParams.textures    = texturesBuffer.as<cudaTextureObject_t>();
    launchParams.numTextures = static_cast<int>(textureObjects.size());

    // uploadScene() already sent the shapes with textureIndex = -1: send them again
    shapesBuffer.allocAndUpload(hostShapes);
    launchParams.shapes = shapesBuffer.as<GPUShape>();
}

// =====================================================================
// 7. Shader Binding Table
// =====================================================================

void OptixRenderer::buildSBT()
{
    // Raygen: one record
    std::vector<RaygenRecord> raygenRecords;
    for (OptixProgramGroup pg : raygenPGs)
    {
        RaygenRecord rec = {};
        OPTIX_CHECK(optixSbtRecordPackHeader(pg, &rec));
        raygenRecords.push_back(rec);
    }
    raygenRecordsBuffer.allocAndUpload(raygenRecords);
    sbt.raygenRecord = raygenRecordsBuffer.devicePtr();

    // Miss: one record per ray type, in RayType order
    std::vector<MissRecord> missRecords;
    for (OptixProgramGroup pg : missPGs)
    {
        MissRecord rec = {};
        OPTIX_CHECK(optixSbtRecordPackHeader(pg, &rec));
        missRecords.push_back(rec);
    }
    missRecordsBuffer.allocAndUpload(missRecords);
    sbt.missRecordBase          = missRecordsBuffer.devicePtr();
    sbt.missRecordStrideInBytes = sizeof(MissRecord);
    sbt.missRecordCount         = static_cast<unsigned int>(missRecords.size());

    // Hitgroup: one record per (GeometryKind, ray type), in hitgroupPGs order:
    //   [analytic-radiance, analytic-shadow, triangles-radiance, triangles-shadow, mesh-radiance, mesh-shadow]
    // optixTrace picks: instance sbtOffset (kind * RAY_TYPE_COUNT) + ray type (optixTrace's sbtOffset).
    // Each GAS has a single SBT record, so the sbtStride term is always * 0.
    std::vector<HitgroupRecord> hitgroupRecords;
    for (OptixProgramGroup pg : hitgroupPGs)
    {
        HitgroupRecord rec = {};
        OPTIX_CHECK(optixSbtRecordPackHeader(pg, &rec));
        hitgroupRecords.push_back(rec);
    }
    hitgroupRecordsBuffer.allocAndUpload(hitgroupRecords);
    sbt.hitgroupRecordBase          = hitgroupRecordsBuffer.devicePtr();
    sbt.hitgroupRecordStrideInBytes = sizeof(HitgroupRecord);
    sbt.hitgroupRecordCount         = static_cast<unsigned int>(hitgroupRecords.size());
}

// =====================================================================
// Per frame
// =====================================================================

void OptixRenderer::computeFinalPixelColors()
{
    // fbColor holds the sum of (frameID + 1) frames when accumulating, so average by that count
    launchFinalPixelColors(fbColor.as<float4>(), finalColorBuffer.as<uint32_t>(),
                           launchParams.frame.size, launchParams.frame.frameID + 1, stream);
}
