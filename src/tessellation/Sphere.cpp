#include "tessellation/Sphere.h"

#include <algorithm>
#include <cmath>

// param1: latitude bands (>= 2). param2: longitude wedges (>= 3).
std::vector<float> Sphere::generate(int param1, int param2) const
{
    const int stacks = std::max(param1, 2);
    const int slices = std::max(param2, 3);
    const float pi = glm::pi<float>();

    std::vector<float> data;
    data.reserve(stacks * slices * 6 * FLOATS_PER_VERTEX);

    // phi from 0 (top pole) to pi (bottom pole); the normal is the direction from the centre
    auto at = [&](int i, int s) {
        const float phi = pi * i / stacks;
        const float theta = 2.f * pi * s / slices;
        return ringPoint(theta, std::sin(phi), std::cos(phi));   // unit length
    };
    auto vert = [&](const glm::vec3& n) { pushVertex(data, RADIUS * n, n); };

    for (int s = 0; s < slices; ++s)
        for (int i = 0; i < stacks; ++i)
        {
            // Stepping down in phi then around in theta is counter-clockwise from outside
            const glm::vec3 a = at(i, s), b = at(i + 1, s), c = at(i + 1, s + 1), d = at(i, s + 1);
            if (i < stacks - 1) { vert(a); vert(b); vert(c); }   // b == c at the bottom pole
            if (i > 0)          { vert(a); vert(c); vert(d); }   // a == d at the top pole
        }
    return data;
}
