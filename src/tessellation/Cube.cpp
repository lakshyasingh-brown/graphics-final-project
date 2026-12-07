#include "tessellation/Cube.h"

#include <algorithm>

// param1: tiles per face edge (>= 1). param2 is unused.
std::vector<float> Cube::generate(int param1, int /*param2*/) const
{
    // Have at least 1 tile per face edge
    const int n = std::max(param1, 1);

    // Just reserving the size beforehand - 6 faces * n * n (tiles) * 6 (vertices/tile) * 6 (floats/vertex)
    std::vector<float> data;
    data.reserve(6 * n * n * 6 * FLOATS_PER_VERTEX);

    // Each face: outward normal + in-plane axes u, v with cross(u, v) == normal,
    // so stepping +u then +v is counter-clockwise from outside
    struct Face {
        glm::vec3 normal;
        glm::vec3 u;
        glm::vec3 v;
    };

    // normal, u, v :: Z, X, Y
    const glm::vec3 X(1.f, 0.f, 0.f), Y(0.f, 1.f, 0.f), Z(0.f, 0.f, 1.f);
    const Face faces[6] = {
        { Z,  X,  Y}, {-Z, -X,  Y},
        { X, -Z,  Y}, {-X,  Z,  Y},
        { Y,  X, -Z}, {-Y,  X,  Z},
    };

    for (const Face& f : faces)
    {
        // Bottom left corner
        const glm::vec3 origin = 0.5f * (f.normal - f.u - f.v);

        // Get a grid point on the face (i & j run from [0, n])
        auto at = [&](int i, int j) {
            return origin + (float(i) / n) * f.u + (float(j) / n) * f.v;
        };

        // Visit every tile: i is column along u, j is row along v
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j)
            {
                // Counter clockwise - 4 corners starting from bottom left
                const glm::vec3 a = at(i, j), b = at(i + 1, j), c = at(i + 1, j + 1), d = at(i, j + 1);
                pushVertex(data, a, f.normal); pushVertex(data, b, f.normal); pushVertex(data, c, f.normal);
                pushVertex(data, a, f.normal); pushVertex(data, c, f.normal); pushVertex(data, d, f.normal);
            }
    }
    return data;
}
