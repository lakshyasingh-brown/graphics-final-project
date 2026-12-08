#include "shape.h"

Shape::Shape() {}

Shape::~Shape()
{
}

Ray Shape::ray_at_time(const Ray &obj_ray) const
{
    // ray original pos -  the new pos based on velocity and time
    return Ray{obj_ray.pos - glm::vec4(shape_velocity * obj_ray.time, 0), obj_ray.dir, obj_ray.time};
}

std::optional<float> Shape::intersect(const Ray &transformed_ray) const
{
    std::set<float> all_ts = get_hits(ray_at_time(transformed_ray));

    if (all_ts.empty())
    {
        return std::nullopt;
    }
    else
    {
        return *all_ts.begin();
    }
}

bool Shape::intersect_range(const Ray &object_space_ray, float &t0, float &t1) const
{
    std::set<float> all_ts = get_hits(ray_at_time(object_space_ray));

    // More than one hit, get the first and last
    if (all_ts.size() >= 2)
    {
        t0 = *all_ts.begin();
        t1 = *all_ts.rbegin();
        return true;
    }
    else if (all_ts.size() == 1)
    {
        // Just one hit so ray probably started inside volume. Set t0 to be 0
        t0 = 0;
        t1 = *all_ts.begin();
        return true;
    }
    else
    {
        return false;
    }
}

std::optional<float> Shape::get_potential_t_for_plane(const Ray &transformed_ray, PlaneType plane, float plane_location) const
{
    // Guarding against div by 0.

    std::uint8_t plane_type = static_cast<std::uint8_t>(plane);

    if (transformed_ray.dir[plane_type] == 0)
    {
        return std::nullopt;
    }

    // Recall that ray = P + td;
    // The ray will have to be at the Plane's location, so this is easy to solve by saying
    // Ray - p / d = t;
    float t = (plane_location - transformed_ray.pos[plane_type]) / transformed_ray.dir[plane_type];

    if (t > 0)
    {
        return t;
    }

    return std::nullopt;
}