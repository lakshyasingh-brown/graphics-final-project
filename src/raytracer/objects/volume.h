#ifndef VOLUME_H
#define VOLUME_H

#include <glm/glm.hpp>
#include <vector>
#include <memory>

#include "utils/ray.h"
#include "utils/scenedata.h"
#include "shape.h"

// Represents our volume object;
// Starting with a sphere right now ...
// Will update as I move on

// Everything in object space
class Volume
{
public:
    Volume();

    bool intersectRange(const Ray &world_ray, float &t0, float &t1) const;

    glm::vec4 shade(const Ray &world_ray,
                    float t0, float t1,
                    glm::vec4 background_color,
                    const std::vector<SceneLightData> &lights) const;

    // Took me a while to get this but essentially:
    // When light hits particle it scatters in a variety of
    // directions. Phase func calculates the prob distribution of
    // all directions light scatters ...
    static float phase(float g, float cos_theta);

    // For heterogenoeus medium. Density across a medium isn't uniform
    // so this function returns a value from [0, 1] for various points
    // within the object. The points come in, in world space, but we
    // convert to object space within the function.
    // Density scales the absorption and scatter coeffs to simulate
    // non uniform (heterogeneous) mediums.
    float density(glm::vec3 world_point) const;

    // object => world
    glm::mat4 ctm{1.f};

    // world => object
    glm::mat4 inverse_ctm{1.f};

    // absorption_coeff
    float sigma_a = 0.5;

    // scattering_coeff
    float sigma_s = 0.5;

    // for phase
    float g = 0;

    // target_step size for ray marching; might leaves gaps
    // so we'll have a local one to ensure we cover full distance
    float target_step_size_ = 0.2;
    float target_light_step_size_ = 0.2;

    float procedural_noise_frequency = 3;

    // fbm knobs
    size_t num_octaves = 5;
    bool use_fbm = true;
    // Gap btwn successive frequencies
    float lunarcity = 2.f;
    float H_fractal_increments = 0.4f;

    // smoothstep's edge0: where the edge fade starts
    float falloff_start = 0.8f;

    // jittering avoids banding, but we're trading
    // banding for noise...
    bool jitter = true;

    const float LOWEST_ATTENUATION = 1e-3;

    // represents a factor by which we wanna play russian roullete.
    // We kill the photon D-1 times and it survives 1 time with the full
    // force of D.
    const float D = 5.f;

    // MAX NUMBER OF STEPS WE WANNA RAY MARCH
    static constexpr int MAX_STEPS = 512;

    PrimitiveType shape_type = PrimitiveType::PRIMITIVE_SPHERE;
    std::unique_ptr<Shape> shape;
};

#endif // VOLUME_H
