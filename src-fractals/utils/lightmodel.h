#ifndef LIGHTMODEL_H
#define LIGHTMODEL_H

#include <glm/glm.hpp>
#include "rgba.h"
#include "geometry/shape.h"
#include "raytracer/raytracer.h"
#include "utils/imagereader.h"


RGBA getColor(const glm::vec4 eye_world, const glm::vec4 d_world, Intersection closest_i,
              const RayTraceScene &scene,
              const RayTracer &rayTracer);


glm::vec4 phong(const glm::vec4 position, const glm::vec4 directionToCamera,
                glm::vec4 normal,
                const Intersection& i,
                const RayTraceScene &scene,
                const RayTracer &rayTracer);


glm::vec4 getColorWithDepth(const glm::vec4 eye_world, const glm::vec4 d_world, const Intersection closest_i,
                            const RayTraceScene &scene,
                            const RayTracer &rayTracer,
                            int depth);


glm::vec4 lightFromReflection(const glm::vec4 position, const glm::vec4 directionToCamera,
                              const glm::vec4 normal,
                              const Intersection& i,
                              const RayTraceScene &scene,
                              const RayTracer &rayTracer,
                              const int depth);

glm::vec4 lightFromRefraction(const glm::vec4 position, const glm::vec4 directionToCamera,
                              glm::vec4 normal,
                              const Intersection& i,
                              const RayTraceScene &scene,
                              const RayTracer &rayTracer,
                              const int depth);

#endif // LIGHTMODEL_H
