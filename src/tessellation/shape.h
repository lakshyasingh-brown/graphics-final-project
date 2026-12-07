#pragma once

#include <memory>
#include <vector>
#include <glm/glm.hpp>
#include <glm/gtc/constants.hpp>
#include "scene/scenedata.h"

// A tessellated unit primitive, centred at the origin and fitting in [-0.5, 0.5]^3.
// generate() returns triangles as interleaved [pos.xyz, normal.xyz] floats,
// counter-clockwise when seen from outside, with unit object-space normals
class Shape
{
public:
    virtual ~Shape() = default;

    virtual std::vector<float> generate(int param1, int param2) const = 0;

    // Sphere / Cube / Cylinder / Cone for the primitive type, nullptr for anything else
    static std::unique_ptr<Shape> create(PrimitiveType type);

    static constexpr int FLOATS_PER_VERTEX = 6;

protected:
    static void pushVertex(std::vector<float>& data, const glm::vec3& pos, const glm::vec3& normal);

    // Point at angle theta and radius r around the y axis
    // theta increases counter-clockwise when looking down from +y
    static glm::vec3 ringPoint(float theta, float r, float y);

    // Flat disk of radius 0.5 at height y, split into `rings` rings and `slices` wedges
    // Faces +y if `up`, otherwise -y (with the winding reversed)
    // Shared by the cone base and both cylinder caps
    static void appendCap(std::vector<float>& data, float y, bool up, int rings, int slices);

    static constexpr float RADIUS = 0.5f;
};
