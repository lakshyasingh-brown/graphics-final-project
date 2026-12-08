#pragma once

#include <glm/glm.hpp>
#include "utils/ini_utils.h"
#include "utils/rgba.h"
#include "geometry/shape.h"

#define RAY_TRACE_MAX_DEPTH 4
#define RAY_TRACE_DEFAULT_SPP 64


struct MarchSettings{
    bool rayMarch;
    bool sphereTrace;
    int maxSteps = 256;
};

// A forward declaration for the RaytraceScene class

class RayTraceScene;

// A class representing a ray-tracer

class RayTracer
{
public:
    struct Config {
        bool enableShadow        = false;
        bool enableReflection    = false;
        bool enableRefraction    = false;
        bool enableTextureMap    = false;
        TextureFilterType textureFilterType = TextureFilterType::Nearest;
        bool enableParallelism   = false;
        bool enableSuperSample   = false;
        bool enableAcceleration  = false;
        bool enableDepthOfField  = false;
        int maxRecursiveDepth    = RAY_TRACE_MAX_DEPTH;
        int samplesPerPixel      = RAY_TRACE_DEFAULT_SPP;
        SuperSamplerPattern superSamplerPattern = SuperSamplerPattern::Grid;
        bool onlyRenderNormals   = false;
        bool enableMipMapping    = false;
        bool enableAdaptiveSampling = false;
        bool enableMipDebugColors = false;
        float adaptiveSamplingThreshold = .02;
        MarchSettings ms {false, false};
    };
public:
    RayTracer(Config config);

    // Renders the scene synchronously.
    // The ray-tracer will render the scene and fill imageData in-place.
    // @param imageData The pointer to the imageData to be filled.
    // @param scene The scene to be rendered.
    void render(RGBA *imageData, const RayTraceScene &scene);
    const Config& getConfig() const;

    void generateSampleDirections(std::vector<glm::vec4>& sampleDirections, glm::vec4& eye_view, const glm::mat4 &view_to_world,
                                  float U, float V, float k,
                                  float height, float width,
                                  int pixel_i, int pixel_j,
                                  std::uniform_real_distribution<float> uni, std::mt19937 rng);

    const std::optional<Intersection> traceRay(glm::vec4 eye_world, glm::vec4 d_world, const RayTraceScene &scene) const;



    std::atomic<long long> m_totalSamples{0};

private:
    const Config m_config;
};

