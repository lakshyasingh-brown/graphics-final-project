#include "tessellation/Cone.h"

#include <algorithm>
#include <cmath>

namespace
{
    // Slope x^2 + z^2 = ((0.5 - y) / 2)^2 has gradient proportional to (cos, 0.5, -sin)
    // at angle theta (in Shape::ringPoint's convention), independent of height
    glm::vec3 slopeNormal(float theta)
    {
        return glm::normalize(glm::vec3(std::cos(theta), 0.5f, -std::sin(theta)));
    }
}

// param1: vertical slices on the slope and rings on the base (>= 1).
// param2: radial wedges (>= 3).
std::vector<float> Cone::generate(int param1, int param2) const
{
    const int stacks = std::max(param1, 1);
    const int slices = std::max(param2, 3);
    const float dTheta = 2.f * glm::pi<float>() / slices;

    std::vector<float> data;
    data.reserve((2 * stacks * slices * 3) * FLOATS_PER_VERTEX * 2);

    for (int s = 0; s < slices; ++s)
    {
        const float t0 = s * dTheta, t1 = (s + 1) * dTheta;
        const glm::vec3 n0 = slopeNormal(t0), n1 = slopeNormal(t1);
        // The apex has no single normal; use the wedge's middle so shading stays smooth
        const glm::vec3 nTip = slopeNormal(0.5f * (t0 + t1));

        for (int i = 0; i < stacks; ++i)
        {
            const float y0 = -0.5f + float(i) / stacks, y1 = -0.5f + float(i + 1) / stacks;
            const float r0 = 0.5f * (0.5f - y0), r1 = 0.5f * (0.5f - y1);
            const glm::vec3 a = ringPoint(t0, r0, y0), b = ringPoint(t1, r0, y0);
            const glm::vec3 c = ringPoint(t1, r1, y1), d = ringPoint(t0, r1, y1);

            if (i == stacks - 1)   // top band meets at the apex (c == d)
            {
                pushVertex(data, a, n0); pushVertex(data, b, n1); pushVertex(data, c, nTip);
            }
            else
            {
                pushVertex(data, a, n0); pushVertex(data, b, n1); pushVertex(data, c, n1);
                pushVertex(data, a, n0); pushVertex(data, c, n1); pushVertex(data, d, n0);
            }
        }
    }

    appendCap(data, -0.5f, false, stacks, slices);
    return data;
}
