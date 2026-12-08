#pragma once
#include <glm/glm.hpp>

struct Ray
{
    glm::vec4 pos;
    glm::vec4 dir;
    float time = 0.f; // time for motion blur
};

// Goal: How a change in mvt of image plane results in a space covered
// in a texel...
struct RayDifferentials
{

    // Ray = p + td;

    // p = p0 + tdir
    // d(p)/dx; dp/dy
    glm::vec3 partial_p_partial_x;
    glm::vec3 partial_p_partial_y;

    // since d i sthe direction of a ray lets's store it's derivarine
    // d(dir)/dx and d(dir)/dy
    glm::vec3 partial_d_partial_x;
    glm::vec3 partial_d_partial_y;

    // Will also need d(t)/d, but t is a function of an intersection hit
    // not necessarily a function of the ray inherently.
    // so we'll compyte it when we have a hit. It also depends on the
    // surface normal.
};
