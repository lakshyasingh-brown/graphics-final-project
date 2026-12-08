#include "sphere.h"
#include <cmath>
#include <algorithm>
#include <glm/gtc/constants.hpp>

Sphere::Sphere() {}

std::set<float> Sphere::get_hits(const Ray &transformed_ray) const
{

    // F(x) = x^2 + y^2 + z^2 - R^2
    // solving for F(P +td)
    // After solving for sphere, I get the following as a, b and c for the
    // formula at^2 + bt + c;

    // a = (dx^2 + dy^2 + dz^2);
    // b = 2(Pxdx + Pydy + Pzdz)
    // c = (Px^2 + Py^2 + Pz^2 - 0.25) which is  R^2

    const auto &pos = transformed_ray.pos;
    const auto &dir = transformed_ray.dir;

    // a = (dx^2 + dy^2 + dz^2);
    float a = std::pow(dir[0], 2) + std::pow(dir[1], 2) + std::pow(dir[2], 2);

    // b = 2(Pxdx + Pydy + Pzdz)
    float b = 2 * (pos[0] * dir[0] + pos[1] * dir[1] + pos[2] * dir[2]);

    // c = (Px^2 + Py^2 + Pz^2 - 0.25)
    float c = std::pow(pos[0], 2) + std::pow(pos[1], 2) + std::pow(pos[2], 2) - 0.25;

    // roots finding
    float discriminant = std::pow(b, 2) - 4 * a * c;

    // no real roots
    if (discriminant < 0)
    {
        return {};
    }

    float root_of_discriminant = std::sqrt(discriminant);

    float root1 = (-b + root_of_discriminant) / (2 * a);
    float root2 = (-b - root_of_discriminant) / (2 * a);

    std::set<float> candidate_ts;

    if (root1 >= 0)
    {
        candidate_ts.insert(root1);
    }

    if (root2 >= 0)
    {
        candidate_ts.insert(root2);
    }

    return candidate_ts;
}

// Returns the normal at a given point on the shape.
glm::vec3 Sphere::get_normal_at(const glm::vec3 point) const
{
    // (fx) = x^2 + y^2 + z^2 - R^2
    // df/dx = 2x,2y,2z
    return 2.0f * point;
}

glm::vec2 Sphere::get_uv_at(const glm::vec3 point) const
{

    // atan2(z/x)
    float theta = glm::atan(point[2], point[0]);

    float u = 0.f;
    float v = 0.f;

    if (theta < 0)
    {
        u = -theta / (2 * glm::pi<float>());
    }
    else
    {
        u = 1 - (theta / (2 * glm::pi<float>()));
    }

    // y/r
    float v_comp = point[1] / 0.5;

    v_comp = glm::clamp(v_comp, -1.f, 1.f);

    v = glm::asin(v_comp);

    v /= glm::pi<float>();

    v += 0.5;

    // poles, set u to be .5
    if (v_comp == -1 || v_comp == 1)
    {
        u = 0.5;
    }

    return glm::vec2{u, v};
}

std::pair<glm::vec3, glm::vec3> Sphere::get_partial_uv_partial_p_gradients(const glm::vec3 point) const
{

    float epsilon = 0.0001;
    // side
    // atan2(z/x)
    // start from du = (z, 0, -x) / 2*pi*(x^2 + z^2);
    float r_sqr = (point.x * point.x) + (point.z * point.z);
    if (r_sqr < epsilon)
    {
        return std::make_pair(glm::vec3(0), glm::vec3(0));
    }
    // side
    // atan2(z/x)
    // start from du = (z, 0, -x) / 2*pi*(x^2 + z^2);
    glm::vec3 u_gradient{point[2], 0, -point[0]};
    u_gradient /= 2 * glm::pi<float>() * r_sqr;

    glm::vec3 v_gradient(0);
    if (0.25 - std::pow(point[1], 2) > epsilon)
    {
        float y_component_of_v_gradient = 1 / (glm::pi<float>() * glm::sqrt(0.25 - std::pow(point[1], 2)));
        v_gradient = glm::vec3{0, y_component_of_v_gradient, 0};
    }

    return std::make_pair(u_gradient, v_gradient);
}

glm::vec3 Sphere::get_partial_normal(const glm::vec3 point, const glm::vec3 partial_P_obj) const
{
    return 2.f * partial_P_obj;
}

float Sphere::edge_distance(glm::vec3 p) const
{
    return glm::length(p) / 0.5;
}