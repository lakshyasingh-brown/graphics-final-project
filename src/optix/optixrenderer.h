// I have adapted the class from Ingo Wald's boilerplate
// OptiX course:
// https://github.com/ingowald/optix7course

#pragma once

#include <cuda_runtime.h>
#include <optix.h>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "optix/CUDABuffer.h"
#include "shared/LaunchParams.h"
#include "scene/sceneparser.h"
#include "scene/objloader.h"

// Host-side camera description (converted to a GPUCamera for the device)
struct CameraView
{
    float3 from;   // camera position: *from* where we are looking
    float3 at;     // the point we are looking *at*
    float3 up;     // general up vector
};

// Order of execution:
//
//   constructor:  1. initOptix -> 2. createContext -> 3. createModule
//                 -> 4. createRaygenPrograms / createMissPrograms / createHitgroupPrograms
//                 -> 5. createPipeline -> 6. buildAccel (+ createTextures) -> 7. buildSBT
//
//   every frame:  resize (only when the size changes) -> setCamera -> render -> downloadPixels
class  OptixRenderer
{
public:
    // =====================================================================
    // Public interface (what main.cpp calls)
    // =====================================================================

    // How the unit primitives are built into the acceleration structure (fixed at construction)
    struct GeometryOptions
    {
        bool tessellate = false;   // false: exact analytic shapes, true: Project 5 triangle meshes
        int  param1     = 20;      // tessellation parameters, as in Project 5's generate(param1, param2)
        int  param2     = 20;
    };

    // Runs all of the one-time setup (steps 1-7 below)
    OptixRenderer(const std::string& modulePath, const RenderData& scene,
                  const GeometryOptions& geometry);

    // Default geometry options. A delegating constructor instead of `= {}` as a default argument:
    // Clang rejects that while GeometryOptions' member initializers are still incomplete
    OptixRenderer(const std::string& modulePath, const RenderData& scene)
        : OptixRenderer(modulePath, scene, GeometryOptions{}) {}
    ~OptixRenderer();

    OptixRenderer(const OptixRenderer&) = delete;
    OptixRenderer& operator=(const OptixRenderer&) = delete;

    // (Re)allocate the frame buffers for a new resolution
    void resize(const int2& newSize);

    // Set the camera to render with (restarts accumulation).
    void setCamera(const CameraView& camera, bool continuous = false);

    // Render one frame: fill LaunchParams, optixLaunch, convert to rgba8
    void render();

    // Copy the finished rgba8 image from the GPU into h_pixels (width * height entries)
    void downloadPixels(uint32_t h_pixels[]);

    // Feature toggles from the .ini, copied into LaunchParams by render()
    struct Features
    {
        bool enableShadows      = false;
        bool enableReflection   = false;
        bool enableRefraction   = false;
        bool enableTextureMap   = false;
        int  samplesPerPixel    = 1;
        int  superSamplePattern = SUPERSAMPLE_GRID;   // SuperSamplePattern (LaunchParams.h)
        int  maxRecursiveDepth  = 4;
        bool onlyRenderNormals  = false;
        int  areaLightSamples   = 0;      // 0 = Sam's full grid every frame, N = N random cells per frame
        int  marchSteps         = 256;    // sphere-tracing step cap for the SDF fractals
        bool volumeShadows      = true;   // opaque objects shadow the fog/clouds (light shafts)
    } features;

protected:
    // =====================================================================
    // 1. Initialize CUDA + OptiX
    // =====================================================================

    // Wake up the GPU (CUDA) and load the OptiX functions from the driver
    void initOptix();

    // =====================================================================
    // 2. Device context
    // =====================================================================

    // Create the OptiX context ("session" on the GPU) and a stream (queue for GPU work)
    void createContext();

    CUstream           stream       = nullptr;
    cudaDeviceProp     deviceProps  = {};
    OptixDeviceContext optixContext = nullptr;

    // =====================================================================
    // 3. Module (the compiled programs.cu)
    // =====================================================================

    // Load the compiled device programs (OPTIX_MODULE_FILE) onto the GPU
    void createModule();

    std::string modulePath;   // path of the compiled programs.cu, from the constructor

    OptixModule                 module = nullptr;
    OptixModuleCompileOptions   moduleCompileOptions   = {};
    OptixPipelineCompileOptions pipelineCompileOptions = {};   // shared by the module and the pipeline

    // =====================================================================
    // 4. Program groups (which function in programs.cu runs when)
    // =====================================================================

    void createRaygenPrograms();     // __raygen__   : start of each pixel (camera ray)
    void createMissPrograms();       // __miss__     : ray hit nothing (one per ray type)
    // __intersection__ + __closesthit__ : ray hit a shape.
    // One per (GeometryKind, ray type), at index kind * RAY_TYPE_COUNT + rayType;
    // the triangle ones have no intersection program (OptiX's built-in one is used).
    void createHitgroupPrograms();

    std::vector<OptixProgramGroup> raygenPGs;
    std::vector<OptixProgramGroup> missPGs;
    std::vector<OptixProgramGroup> hitgroupPGs;

    // =====================================================================
    // 5. Pipeline (all program groups bundled into one runnable package)
    // =====================================================================

    void createPipeline();

    OptixPipeline            pipeline = nullptr;
    OptixPipelineLinkOptions pipelineLinkOptions = {};

    // =====================================================================
    // 6. Scene data on the GPU: acceleration structure, meshes, textures
    // =====================================================================

    // Convert RenderData to GPU structs (shapes, lights, camera, globals) and upload them
    void uploadScene(const RenderData& scene);

    // Build the acceleration structure and return the handle of its top level:
    //   bottom level: one GAS per unit shape type (analytic AABB or tessellated triangles)
    //   top level:    an IAS with one instance per scene shape (transform = CTM)
    OptixTraversableHandle buildAccel();

    // One GAS per shape type, in geometry.tessellate's representation
    void buildShapeGASes(OptixTraversableHandle handles[SHAPE_TYPE_COUNT]);

    // optixAccelBuild for one build input into `output`; returns its handle
    OptixTraversableHandle buildAS(const OptixBuildInput& input, CUDABuffer& output);

    GeometryOptions geometry;            // from the constructor

    std::vector<GPUShape> hostShapes;    // CPU copy of the shapes (instances are built from it)
    CUDABuffer shapesBuffer;             // GPUShape array  -> LaunchParams::shapes
    CUDABuffer lightsBuffer;             // GPULight array  -> LaunchParams::lights

    CUDABuffer volumesBuffer;            // GPUVolume array -> LaunchParams::volumes

    // Upload texture images and create CUDA texture objects for them
    void createTextures();

    // Texture file of each entry in hostShapes ("" = no texture), filled by uploadScene()
    std::vector<std::string> shapeTextureFiles;
    CUDABuffer texturesBuffer;   // cudaTextureObject_t array -> LaunchParams::textures

    CUDABuffer gasBuffers[SHAPE_TYPE_COUNT];    // bottom level: one GAS per shape type
    CUDABuffer meshBuffers[SHAPE_TYPE_COUNT];   // tessellated vertices per shape type (triangle mode) -> LaunchParams::meshes
    CUDABuffer asBuffer;                        // top level: the IAS

    // OBJ meshes (scene primitives of type "mesh"): each distinct file is loaded once in
    // uploadScene() and gets its own GAS in buildAccel(); shapes using it share that GAS.
    std::vector<ObjMesh>                     hostObjMeshes;    // freed once the GASes are built
    std::vector<std::unique_ptr<CUDABuffer>> objMeshGAS;       // one GAS per mesh
    std::vector<std::unique_ptr<CUDABuffer>> objMeshNormals;   // float3 per corner -> GPUMesh::normals
    std::vector<std::unique_ptr<CUDABuffer>> objMeshUVs;       // float2 per corner -> GPUMesh::uvs
    CUDABuffer                               objMeshesBuffer;  // GPUMesh array -> LaunchParams::objMeshes

    // One GAS per OBJ mesh; fills LaunchParams::objMeshes. handles[i] is mesh i's GAS
    void buildObjMeshGASes(std::vector<OptixTraversableHandle>& handles);

    // One pixel array + texture object per texture
    std::vector<cudaArray_t>         textureArrays;
    std::vector<cudaTextureObject_t> textureObjects;

    // =====================================================================
    // 7. Shader Binding Table (lookup table: ray type + object -> program + data)
    // =====================================================================

    void buildSBT();

    CUDABuffer raygenRecordsBuffer;
    CUDABuffer missRecordsBuffer;
    CUDABuffer hitgroupRecordsBuffer;
    OptixShaderBindingTable sbt = {};

    // =====================================================================
    // Per frame: launch parameters, frame buffers, camera
    // =====================================================================

    // Run a CUDA kernel that turns fbColor (float4) into finalColorBuffer (rgba8)
    void computeFinalPixelColors();

    LaunchParams launchParams = {};  // host copy that's uploaded every frame
    CUDABuffer launchParamsBuffer;   // LaunchParams on the GPU (`params` in programs.cu)
    CUDABuffer fbColor;              // float4 render target (running sum when accumulating)
    CUDABuffer finalColorBuffer;     // rgba8 image that downloadPixels() copies back
};
