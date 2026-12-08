#include "cube.h"
#include <set>
#include <cmath>
#include <array>

Cube::Cube() {}

std::set<float> Cube::get_hits(const Ray &transformed_ray) const
{

    std::set<float> candidate_ts;

    constexpr auto Planes = std::array{
        PlaneType::X_PLANE,
        PlaneType::Y_PLANE,
        PlaneType::Z_PLANE};

    // lambda to help know if I should include a point for a given t
    // essentially, this just checks t has a value and that the point given
    // is within bounds of the other axis.
    // Defining within bounds is literally just checking
    // straight up lowerbound < point < upperbound
    auto should_include_t = [&transformed_ray](std::optional<float> t, PlaneType plane) -> bool
    {
        if (!t.has_value())
        {
            return false;
        }
        glm::vec4 point = transformed_ray.pos + t.value() * transformed_ray.dir;

        std::uint8_t current_plane = static_cast<std::uint8_t>(plane);

        std::uint8_t other_plane_1 = (current_plane + 1) % static_cast<std::uint8_t>(PlaneType::COUNT);
        std::uint8_t other_plane_2 = (current_plane + 2) % static_cast<std::uint8_t>(PlaneType::COUNT);

        bool other_plane1_within = point[other_plane_1] > -0.5 && point[other_plane_1] < 0.5;
        bool other_plane2_within = point[other_plane_2] > -0.5 && point[other_plane_2] < 0.5;

        return other_plane1_within && other_plane2_within;
    };

    // Do -0.5 and 0.5 for each plane ...
    for (PlaneType plane : Planes)
    {
        std::optional<float> t1 = get_potential_t_for_plane(transformed_ray, plane, /*plane_location*/ 0.5);
        std::optional<float> t2 = get_potential_t_for_plane(transformed_ray, plane, /*plane_location*/ -0.5);

        if (should_include_t(t1, plane))
        {
            candidate_ts.insert(t1.value());
        }
        if (should_include_t(t2, plane))
        {
            candidate_ts.insert(t2.value());
        }
    }

    return candidate_ts;
}

// Returns the normal at a given point on the shape.
glm::vec3 Cube::get_normal_at(const glm::vec3 point) const
{
    float epsilon = 0.0001;

    bool x_top = std::abs(point[0] - 0.5) < epsilon;
    bool x_bottom = std::abs(point[0] - (-0.5)) < epsilon;

    bool y_top = std::abs(point[1] - 0.5) < epsilon;
    bool y_bottom = std::abs(point[1] - (-0.5)) < epsilon;

    bool z_top = std::abs(point[2] - 0.5) < epsilon;
    bool z_bottom = std::abs(point[2] - (-0.5)) < epsilon;

    // can modify this to 3 branches but not necessary rn.
    if (x_top)
    {
        return glm::vec3{1, 0, 0};
    }
    else if (x_bottom)
    {
        return glm::vec3{-1, 0, 0};
    }
    else if (y_top)
    {
        return glm::vec3{0, 1, 0};
    }
    else if (y_bottom)
    {
        return glm::vec3{0, -1, 0};
    }
    else if (z_top)
    {
        return glm::vec3{0, 0, 1};
    }
    else if (z_bottom)
    {
        return glm::vec3{0, 0, -1};
    }
    else
    {
        // default return 1,0,0. Don't think we'll hit this but oh well
        return glm::vec3{1, 0, 0};
    }
}

glm::vec2 Cube::get_uv_at(const glm::vec3 point) const
{

    // face, use the normal to get the face for this hit point...
    auto face_normal = get_normal_at(point);

    // uv => 0.5 right, 0.5 up at each face
    if (face_normal == glm::vec3{1, 0, 0})
    {
        // x face
        return glm::vec2{-point[2] + 0.5, point[1] + 0.5};
    }
    else if (face_normal == glm::vec3{-1, 0, 0})
    {
        // -ve x face
        return glm::vec2{point[2] + 0.5, point[1] + 0.5};
    }
    else if (face_normal == glm::vec3{0, 1, 0})
    {
        // y face
        return glm::vec2{point[0] + 0.5, -point[2] + 0.5};
    }
    else if (face_normal == glm::vec3{0, -1, 0})
    {
        // -ve y face
        return glm::vec2{point[0] + 0.5, point[2] + 0.5};
    }
    else if (face_normal == glm::vec3{0, 0, 1})
    {
        // z face
        return glm::vec2{point[0] + 0.5, point[1] + 0.5};
    }
    else if (face_normal == glm::vec3{0, 0, -1})
    {
        // -ve z face
        return glm::vec2{-point[0] + 0.5, point[1] + 0.5};
    }
    else
    {
        // won't run but for safety return as though x face
        return glm::vec2{-point[2] + 0.5, point[1] + 0.5};
    }
}

// Returns the uv gradients for the shape
std::pair<glm::vec3, glm::vec3> Cube::get_partial_uv_partial_p_gradients(const glm::vec3 point) const
{
    // face, use the normal to get the face for this hit point...
    auto face_normal = get_normal_at(point);

    // Basically similar to uv, but on this plane, what coord
    // could change and what direction could it change in...

    // uv => 0.5 right, 0.5 up at each face
    if (face_normal == glm::vec3{1, 0, 0})
    {
        // x face
        return std::make_pair(glm::vec3{0, 0, -1}, glm::vec3{0, 1, 0});
    }
    else if (face_normal == glm::vec3{-1, 0, 0})
    {
        // -ve x face
        return std::make_pair(glm::vec3{0, 0, 1}, glm::vec3{0, 1, 0});
    }
    else if (face_normal == glm::vec3{0, 1, 0})
    {
        // y face
        return std::make_pair(glm::vec3{1, 0, 0}, glm::vec3{0, 0, -1});
    }
    else if (face_normal == glm::vec3{0, -1, 0})
    {
        // -ve y face
        return std::make_pair(glm::vec3{1, 0, 0}, glm::vec3{0, 0, 1});
    }
    else if (face_normal == glm::vec3{0, 0, 1})
    {
        // z face
        return std::make_pair(glm::vec3{1, 0, 0}, glm::vec3{0, 1, 0});
    }
    else if (face_normal == glm::vec3{0, 0, -1})
    {
        // -ve z face
        return std::make_pair(glm::vec3{-1, 0, 0}, glm::vec3{0, 1, 0});
    }
    else
    {
        // won't run but for safety return as though x face
        return std::make_pair(glm::vec3{0, 0, -1}, glm::vec3{0, 1, 0});
    }
}

glm::vec3 Cube::get_partial_normal(const glm::vec3 point, const glm::vec3 partial_P_obj) const
{

    // All faces are flat ...
    return glm::vec3(0);
}

float Cube::edge_distance(glm::vec3 p) const
{
    return std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)}) / 0.5;
}
