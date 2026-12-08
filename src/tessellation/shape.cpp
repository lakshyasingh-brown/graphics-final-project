#include "tessellation/shape.h"

#include <cmath>
#include "tessellation/Cone.h"
#include "tessellation/Cube.h"
#include "tessellation/Cylinder.h"
#include "tessellation/Sphere.h"

std::unique_ptr<Shape> Shape::create(PrimitiveType type)
{
    switch (type)
    {
    case PrimitiveType::PRIMITIVE_CUBE:     return std::make_unique<Cube>();
    case PrimitiveType::PRIMITIVE_SPHERE:   return std::make_unique<Sphere>();
    case PrimitiveType::PRIMITIVE_CONE:     return std::make_unique<Cone>();
    case PrimitiveType::PRIMITIVE_CYLINDER: return std::make_unique<Cylinder>();
    default:                                return nullptr;
    }
}

// Append the 6 floats - positions (x,y,z) and normals (x,y,z)
void Shape:: pushVertex(std::vector<float>& data, const glm::vec3& pos, const glm::vec3& normal)
{
    data.insert(data.end(), {pos.x, pos.y, pos.z, normal.x, normal.y, normal.z});
}

// Returns the point on the circle (r cos(theta), y, -r sin(theta))
glm::vec3 Shape::ringPoint(float theta, float r, float y)
{
    return glm::vec3(r * std::cos(theta), y, -r * std::sin(theta));
}

// Builds a flat disk of radius 0.5 at height y
void Shape::appendCap(std::vector<float>& data, float y, bool up, int rings, int slices)
{
    const glm::vec3 n(0.f, up ? 1.f : -1.f, 0.f);
    const float dTheta = 2.f * glm::pi<float>() / slices;

    // Going outward in r then around in theta is counter-clockwise from +y
    // When face is pointing downward, basically swap two opposite corners
    auto tri = [&](const glm::vec3& a, const glm::vec3& b, const glm::vec3& c) {
        pushVertex(data, a, n);
        if (up) { pushVertex(data, b, n); pushVertex(data, c, n); }
        else    { pushVertex(data, c, n); pushVertex(data, b, n); }
    };

    for (int s = 0; s < slices; ++s)
    {
        const float t0 = s * dTheta;
        const float t1 = (s + 1) * dTheta;
        for (int i = 0; i < rings; ++i)
        {
            const float r0 = RADIUS * i / rings;
            const float r1 = RADIUS * (i + 1) / rings;
            const glm::vec3 in0 = ringPoint(t0, r0, y), in1 = ringPoint(t1, r0, y);
            const glm::vec3 out0 = ringPoint(t0, r1, y), out1 = ringPoint(t1, r1, y);

            tri(in0, out0, out1);
            if (i > 0)   // the innermost ring is a single triangle (in0 == in1 at the centre)
                tri(in0, out1, in1);
        }
    }
}
