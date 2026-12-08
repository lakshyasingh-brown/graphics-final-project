#pragma once
#include <optional>
#include "raytracer/raytrace_utils.h"
#include <glm/gtc/constants.hpp>
#include <set>

enum class PlaneType : std::uint8_t
{
    X_PLANE = 0,
    Y_PLANE = 1,
    Z_PLANE = 2,
    COUNT,
};

class Shape
{

public:
    Shape();

    virtual ~Shape();

    // all ts where the ray crosses the surface, in object space, sorted
    virtual std::set<float> get_hits(const Ray &obj_ray) const = 0;

    // distance of a point p from the egde of the shape
    virtual float edge_distance(glm::vec3 p) const = 0;

    std::optional<float> intersect(const Ray &transformed_ray) const;

    bool intersect_range(const Ray &obj_ray, float &t0, float &t1) const;

    // Returns the normal at a given point on the shape.
    virtual glm::vec3 get_normal_at(const glm::vec3 point) const = 0;

    // Returns the uv point at a given point on shape.
    virtual glm::vec2 get_uv_at(const glm::vec3 point) const = 0;

    glm::vec3 shape_velocity{0.f};

    Ray ray_at_time(const Ray &obj_ray) const;

    // ANTI ALIASING FOR OBJECT SPACE
    // CALCULATE du/dP_obj
    // Returns the uv gradients for the shape
    virtual std::pair<glm::vec3, glm::vec3> get_partial_uv_partial_p_gradients(const glm::vec3 point) const = 0;

    virtual glm::vec3 get_partial_normal(const glm::vec3 point, const glm::vec3 partial_P_obj) const = 0;

protected:
    // Unit shapes, that's what we're working with ...
    const float radius = 0.5;

    std::optional<float> get_potential_t_for_plane(const Ray &transformed_ray, PlaneType plane, float plane_location) const;
};