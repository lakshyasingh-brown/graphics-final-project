#include "cylinder.h"
#include <set>
#include <tuple>
#include <cmath>

Cylinder::Cylinder() {}

std::set<float> Cylinder::get_hits(const Ray &transformed_ray) const
{

    // 1. Find potential ts for with body
    auto [t1, t2] = get_potential_t_for_body(transformed_ray);

    // Using a set, but for speed purposes might optimize later
    std::set<float> candidate_ts;

    if (t1.has_value())
    {
        glm::vec4 point = transformed_ray.pos + t1.value() * transformed_ray.dir;

        // might need an epsilon here for comparison purposes..
        if (point[1] > -0.5 && point[1] < 0.5)
        {
            candidate_ts.insert(t1.value());
        }
    }

    if (t2.has_value())
    {
        glm::vec4 point = transformed_ray.pos + t2.value() * transformed_ray.dir;

        // might need an epsilon here for comparison purposes..
        if (point[1] > -0.5 && point[1] < 0.5)
        {
            candidate_ts.insert(t2.value());
        }
    }

    // 2. Find potential t for top cap
    std::optional<float> t3 = get_potential_t_for_plane(transformed_ray, PlaneType::Y_PLANE, /*plane_location*/ 0.5);
    if (t3.has_value())
    {
        glm::vec4 point = transformed_ray.pos + t3.value() * transformed_ray.dir;
        // only include  if x^2 + y^2 is less than R^2
        // include only if it's within the object
        if (std::pow(point[0], 2) + std::pow(point[2], 2) < 0.25)
        {
            candidate_ts.insert(t3.value());
        }
    }

    // 3. Find potential t for bottom cap
    std::optional<float> t4 = get_potential_t_for_plane(transformed_ray, PlaneType::Y_PLANE, /*plane_location*/ -0.5);
    if (t4.has_value())
    {
        glm::vec4 point = transformed_ray.pos + t4.value() * transformed_ray.dir;
        // only include  if x^2 + y^2 is less than R^2
        // meaning only if it's within the object
        if (std::pow(point[0], 2) + std::pow(point[2], 2) < 0.25)
        {
            candidate_ts.insert(t4.value());
        }
    }

    return candidate_ts;
}

// Returns the normal at a given point on the shape.
glm::vec3 Cylinder::get_normal_at(const glm::vec3 point) const
{
    // (fx) = x^2 + y^2 + z^2 - R^2
    // df/dx = 2x,2y,2z
    float epsilon = 0.0001;
    bool y_top = std::abs(point[1] - 0.5) < epsilon;
    bool y_bottom = std::abs(point[1] - (-0.5)) < epsilon;

    if (y_top)
    {
        return glm::vec3{0, 1, 0};
    }
    else if (y_bottom)
    {
        return glm::vec3{0, -1, 0};
    }
    else
    {
        return glm::vec3{2.0f * point[0], 0, 2.0f * point[2]};
    }
}

glm::vec2 Cylinder::get_uv_at(const glm::vec3 point) const
{
    float u = 0.f;
    float v = 0.f;

    // using the normal to know the face ...
    glm::vec3 normal = get_normal_at(point);

    if (normal == glm::vec3{0, 1, 0})
    {
        // y-top
        u = point[0] + 0.5;
        v = -point[2] + 0.5;
    }
    else if (normal == glm::vec3{0, -1, 0})
    {
        // y-bottom y = 0.5
        u = point[0] + 0.5;
        v = point[2] + 0.5;
    }
    else
    {
        // side
        // atan2(z/x)
        float theta = glm::atan(point[2], point[0]);
        if (theta < 0)
        {
            u = -theta / (2 * glm::pi<float>());
        }
        else
        {
            u = 1 - (theta / (2 * glm::pi<float>()));
        }
        v = point[1] + 0.5;
    }

    return glm::vec2{u, v};
}

std::pair<glm::vec3, glm::vec3> Cylinder::get_partial_uv_partial_p_gradients(const glm::vec3 point) const
{
    float epsilon = 0.0001;
    glm::vec3 normal = get_normal_at(point);

    if (normal == glm::vec3{0, 1, 0})
    {
        // y-top
        return std::make_pair(glm::vec3{1, 0, 0}, glm::vec3{0, 0, -1});
    }
    else if (normal == glm::vec3{0, -1, 0})
    {
        // y-bottom y = 0.5
        return std::make_pair(glm::vec3{1, 0, 0}, glm::vec3{0, 0, 1});
    }
    else
    {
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

        glm::vec3 v_gradient{0, 1, 0};

        return std::make_pair(u_gradient, v_gradient);
    }
}

glm::vec3 Cylinder::get_partial_normal(const glm::vec3 point, const glm::vec3 partial_P_obj) const
{
    // Caps case: flat
    if (get_normal_at(point).y != 0)
    {
        return glm::vec3(0);
    }

    // Slanted body (2x, 0, 2z);
    return glm::vec3(2.f * partial_P_obj.x, 0.f, 2.f * partial_P_obj.z);
}

std::tuple<std::optional<float>, std::optional<float>> Cylinder::get_potential_t_for_body(const Ray &transformed_ray) const
{
    // f(x,y,z) = x^2 + z^2 - R^2 <- infinitely along the y axis
    // sove for f(P + td)
    // a <= dx^2 + dz^2
    // b = 2(Pxdx + Pzdz)
    // c = Px^2 + Pz^2 - R^2

    const auto &pos = transformed_ray.pos;
    const auto &dir = transformed_ray.dir;

    // a = dx^2 + dz^2;
    float a = std::pow(dir[0], 2) + std::pow(dir[2], 2);

    // b = 2(Pxdx  + Pzdz)
    float b = 2 * (pos[0] * dir[0] + pos[2] * dir[2]);

    // c = (Px^2 + Py^2 + Pz^2 - 0.25)
    float c = std::pow(pos[0], 2) + std::pow(pos[2], 2) - 0.25;

    // early guard againts 0 a.
    if (a == 0)
    {
        return std::tuple<std::optional<float>, std::optional<float>>{std::nullopt, std::nullopt};
    }

    // roots finding
    float discriminant = std::pow(b, 2) - 4 * a * c;

    // no real roots
    if (discriminant < 0)
    {
        return std::tuple<std::optional<float>, std::optional<float>>{std::nullopt, std::nullopt};
    }

    float root_of_discriminant = std::sqrt(discriminant);

    float root1 = (-b + root_of_discriminant) / (2 * a);
    float root2 = (-b - root_of_discriminant) / (2 * a);

    if (root1 < 0 && root2 < 0)
    {
        return std::tuple<std::optional<float>, std::optional<float>>{std::nullopt, std::nullopt};
    }
    else if (root1 < 0)
    {
        return std::tuple<std::optional<float>, std::optional<float>>{std::nullopt, root2};
    }
    else if (root2 < 0)
    {
        return std::tuple<std::optional<float>, std::optional<float>>{root1, std::nullopt};
    }
    else
    {
        return std::tuple<std::optional<float>, std::optional<float>>{root1, root2};
    }
}

float Cylinder::edge_distance(glm::vec3 p) const
{
    return std::max(glm::length(glm::vec2(p.x, p.z)), std::abs(p.y)) / 0.5;
}
