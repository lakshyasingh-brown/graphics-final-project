#include "cone.h"
#include <set>
#include <tuple>
#include <cmath>

Cone::Cone() {}

std::set<float> Cone::get_hits(const Ray &transformed_ray) const
{

    // 1. Find potential ts for with body
    auto [t1, t2] = get_potential_t_for_slanted_body(transformed_ray);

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

    // 2. Find potential t for flat base cap
    std::optional<float> t3 = get_potential_t_for_plane(transformed_ray, PlaneType::Y_PLANE, -0.5);
    if (t3.has_value())
    {
        glm::vec4 point = transformed_ray.pos + t3.value() * transformed_ray.dir;
        // only include  if x^2 + y^2 is less than R^2
        if (std::pow(point[0], 2) + std::pow(point[2], 2) < 0.25)
        {
            candidate_ts.insert(t3.value());
        }
    }

    return candidate_ts;
}

// Returns the normal at a given point on the shape.
glm::vec3 Cone::get_normal_at(const glm::vec3 point) const
{
    // (fx) = x^2 + y^2 + z^2 - R^2
    // x component => 2x
    // z component => 2z

    // y is special
    // R = ((0.5 - y)/2 )
    // say f(y) = -R^2
    // Chain rule baby ...
    // d(fy)/dy = d(fy)/d(R) * d(R)/d(y)
    // 1. d(fy)/d(R) = -2R
    // 2. d(R)/d(y) = -1/2
    // 3. d(fy)/dy = R

    float epsilon = 0.0001;
    bool y_base = std::abs(point[1] - (-0.5)) < epsilon;

    if (y_base)
    {
        return glm::vec3{0, -1, 0};
    }
    else
    {
        // Recall R = (y_top - y)/M
        float radius = (0.5 - point[1]) / 2;
        return glm::vec3{2.0f * point[0], radius, 2.0f * point[2]};
    }
}

glm::vec2 Cone::get_uv_at(const glm::vec3 point) const
{

    float u = 0.f;
    float v = 0.f;

    // using the normal to know the face ...
    glm::vec3 normal = get_normal_at(point);

    if (point[1] == 0.5)
    {
        // y-top: tip
        u = 0.5;
        v = point[1] + 0.5;
    }
    else if (normal == glm::vec3{0, -1, 0})
    {
        // y-base y = 0.5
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

std::pair<glm::vec3, glm::vec3> Cone::get_partial_uv_partial_p_gradients(const glm::vec3 point) const
{

    float epsilon = 0.0001;
    glm::vec3 normal = get_normal_at(point);

    if (point[1] == 0.5)
    {
        // y-top: tip, nothing is changing
        return std::make_pair(glm::vec3(0), glm::vec3(0));
    }
    else if (normal == glm::vec3{0, -1, 0})
    {
        // y-base y = 0.5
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

glm::vec3 Cone::get_partial_normal(const glm::vec3 point, const glm::vec3 partial_P_obj) const
{

    // Cone's base case: Flat
    if (get_normal_at(point) == glm::vec3(0, -1, 0))
    {
        return glm::vec3(0);
    }

    return glm::vec3(2.f * partial_P_obj.x, -partial_P_obj.y / 2.f, 2.f * partial_P_obj.z);
}

std::tuple<std::optional<float>, std::optional<float>> Cone::get_potential_t_for_slanted_body(const Ray &transformed_ray) const
{
    // f(x,y,z) = x^2 + z^2 - R^2
    // but R = y_top - y / M (y_top == 0.5, M(slope) = 2)
    // so from algo section
    // expand with R and set f(x,y,z) = 0
    // a <= dx^2 + dz^2 - 1/4dy^2
    // b <= 2(Pxdx + Pzdz) - 1/2pydy + 1/4dy
    // c = Px^2 + Pz^2 - 1/4Py^2 + 1/4py - 1/16.
    // soluion only calid if y is btwn -0.5 and 0.5

    const auto &pos = transformed_ray.pos;
    const auto &dir = transformed_ray.dir;

    // a <= dx^2 + dz^2 - 1/4dy^2
    float a = std::pow(dir[0], 2) + std::pow(dir[2], 2) - ((1 / 4.0f) * std::pow(dir[1], 2));

    // b <= 2(Pxdx + Pzdz) - 1/2pydy + 1/4dy
    float b = 2 * (pos[0] * dir[0] + pos[2] * dir[2]) - ((1 / 2.0f) * pos[1] * dir[1]) + ((1 / 4.0f) * dir[1]);

    // c = (Px^2 + Py^2 + Pz^2 - 0.25)
    float c = std::pow(pos[0], 2) + std::pow(pos[2], 2) - ((1 / 4.0f) * std::pow(pos[1], 2)) + ((1 / 4.0f) * pos[1]) - (1 / 16.0f);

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

float Cone::edge_distance(glm::vec3 p) const
{
    return std::max(glm::length(glm::vec2(p.x, p.z)), std::abs(p.y)) / 0.5;
}