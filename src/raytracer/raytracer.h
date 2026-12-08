#pragma once

#include <glm/glm.hpp>
#include "utils/ini_utils.h"
#include "utils/rgba.h"
#include "raytracescene.h"
#include <random>

#include "objects/volume.h"

#define RAY_TRACE_MAX_DEPTH 4
#define RAY_TRACE_DEFAULT_SPP 64

// FOR AREA LIGHTS JITTERING
static constexpr bool AREA_LIGHT_JITTER = true;

// A forward declaration for the RaytraceScene class
class RayTraceScene;

// A class representing a ray-tracer
// Seems like it'll be used to implement the render algo
// so we just have bunch of settings and a render func...
// render would write into imageData that's our rendering buffer.
class RayTracer
{
public:
    struct Config
    {
        bool enableShadow = false;
        bool enableReflection = false;
        bool enableRefraction = false;
        bool enableTextureMap = false;
        TextureFilterType textureFilterType = TextureFilterType::Nearest;
        bool enableParallelism = false;
        bool enableSuperSample = false;
        bool enableAcceleration = false;
        bool enableDepthOfField = false;
        int maxRecursiveDepth = RAY_TRACE_MAX_DEPTH;
        int samplesPerPixel = RAY_TRACE_DEFAULT_SPP;
        SuperSamplerPattern superSamplerPattern = SuperSamplerPattern::Grid;
        bool onlyRenderNormals = false;
        bool enableMipMapping = false;

        // More features ...
        bool mipDebugColors = false;
        bool fullRayDifferentials = true;
    };

    struct MipSelection
    {
        int lower = 0;
        int higher = 0;
        float alpha = 0.f;
    };

public:
    RayTracer(Config config);

    // Renders the scene synchronously.
    // The ray-tracer will render the scene and fill imageData in-place.
    // @param imageData The pointer to the imageData to be filled.
    // @param scene The scene to be rendered.
    void render(RGBA *imageData, const RayTraceScene &scene);

private:
    const Config m_config;

    void render_non_parallel(RGBA *imageData, const RayTraceScene &scene);
    void render_parallel(RGBA *imageData, const RayTraceScene &scene);

    // Refactor: Let's make code better for recursive ray tracing.
    // returns floats of colors
    glm::vec4 trace_ray(const Ray &ray, const RayDifferentials &ray_differentials, int depth, const RayTraceScene &scene);

    // Searches for an object hit within a certain radius.
    std::optional<Hit> search_scene_for_object_hit(const Ray &ray, float radius, const RayTraceScene &scene);

    glm::vec4 phong(glm::vec3 position,
                    glm::vec3 normal,
                    glm::vec3 directionToCamera,
                    const SceneMaterial &material,
                    glm::vec4 object_diffuse_contr,
                    const std::vector<SceneLightData> &lights,
                    const RayTraceScene &scene,
                    float time = 0.f);

    const glm::vec3 getReflectedRay(glm::vec3 normal, glm::vec3 light_direction) const;

    const std::optional<glm::vec3> getRefractedRay(glm::vec3 normal, glm::vec3 incident_ray, float refraction_index_ratio) const;

    glm::vec4 get_texel_for_uv(glm::vec2 uv, const Image *texture_image, float m, float n);

    glm::vec4 sample_bilinear(glm::vec2 uv, const Image *texture_image, float m, float n);

    glm::vec4 sample_texture(glm::vec2 uv, const ObjectRenderData &object, const MipSelection &mip_selection);

    void render_row_chunk(int start, int stop, RGBA *imageData, const RayTraceScene &scene);

    // ANTIALIASING STUFF

    glm::vec2 get_ray_offset_for_pixel(int sample_num, int sample_count, SuperSamplerPattern sample_pattern, std::mt19937 &random_num_generator);

    const int THREAD_COUNT = 4;
    const float EPSILON = 0.001;

    int m_samples_per_pixel_side = 1;
};
