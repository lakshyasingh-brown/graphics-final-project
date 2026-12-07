#include "tessellation/Cylinder.h"

#include <algorithm>
#include <cmath>

// param1: vertical slices on the side and rings on each cap (>= 1).
// param2: radial wedges (>= 3).
std::vector<float> Cylinder::generate(int param1, int param2) const
{
    const int stacks = std::max(param1, 1);
    const int slices = std::max(param2, 3);
    const float dTheta = 2.f * glm::pi<float>() / slices;

    std::vector<float> data;
    data.reserve((2 * stacks * slices * 3) * 2 * FLOATS_PER_VERTEX);

    for (int s = 0; s < slices; ++s)
    {
        const float t0 = s * dTheta, t1 = (s + 1) * dTheta;
        // Side normal (x, 0, z) normalized
        const glm::vec3 n0 = glm::normalize(ringPoint(t0, 1.f, 0.f));
        const glm::vec3 n1 = glm::normalize(ringPoint(t1, 1.f, 0.f));

        for (int i = 0; i < stacks; ++i)
        {
            const float y0 = -0.5f + float(i) / stacks, y1 = -0.5f + float(i + 1) / stacks;
            const glm::vec3 a = ringPoint(t0, RADIUS, y0), b = ringPoint(t1, RADIUS, y0);
            const glm::vec3 c = ringPoint(t1, RADIUS, y1), d = ringPoint(t0, RADIUS, y1);

            // Around in theta then up in y is counter-clockwise from outside
            pushVertex(data, a, n0); pushVertex(data, b, n1); pushVertex(data, c, n1);
            pushVertex(data, a, n0); pushVertex(data, c, n1); pushVertex(data, d, n0);
        }
    }

    appendCap(data,  0.5f, true,  stacks, slices);
    appendCap(data, -0.5f, false, stacks, slices);
    return data;
}
