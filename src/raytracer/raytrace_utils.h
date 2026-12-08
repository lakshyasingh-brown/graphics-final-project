#ifndef RAYTRACE_UTILS_H
#define RAYTRACE_UTILS_H

#include <optional>
#include <vector>
#include <memory>
#include "utils/ray.h"
#include "bvh.h"
#include "utils/imagereader.h"
#include "utils/scenedata.h"

struct ObjectRenderData;

struct Hit
{
    // the t value for this hit
    float t;
    // The pointer to the object corresponding to this hit.
    const ObjectRenderData *object;
};

// Holding info we need to describe the line segment that
// comes as a result of light rays hitting a surface
struct IncidentLightInfo
{
    // unit vector from hit point toward light
    glm::vec3 direction;
    // strength of light at a particular hit point
    float attenuation;
    // how far away the light is
    float distance;
};

IncidentLightInfo get_incident_light_info_for(const SceneLightData &light, glm::vec3 hit_point);

// Used to get a point on an area light
// Adapted from: http://raytracerchallenge.com/bonus/area-light.html
glm::vec3 point_on_light(const SceneLightData &light, int u, int v, bool jitter);

// Gets a ray, transforms it to object space
// Then see if it intersects this object
// if it does, it returns t for the intersection
// if no intersection with this object returns nullopt.
std::optional<float> intersect_object(const Ray &ray, const ObjectRenderData &object);

// closest t found so far.
std::optional<Hit> bvh_traverse(const BVHNode *node,
                                const Ray &ray,
                                const std::vector<ObjectRenderData> &objects,
                                float closest_t);

std::optional<Hit> vanilla_linear_object_traverse(const Ray &ray,
                                                  const std::vector<ObjectRenderData> &objects);

// ANTI-ALIASING
std::unique_ptr<Image> downsample_image(const Image *image, float downsample_factor, bool use_gaussian = false);
#endif // RAYTRACE_UTILS_H
