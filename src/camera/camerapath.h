#pragma once

// A camera path: keyframes at given times, played back along piecewise cubic Bezier curves

//   { "keyframes": [
//       { "t": 0.0, "from": [0, 1, 5], "at": [0, 0, 0], "up": [0, 1, 0] },
//       { "t": 2.0, "from": [5, 2, 0], "at": [0, 0, 0], "up": [0, 1, 0] } ] }
// t is in seconds; from / at / up are in world space

#include <string>
#include <vector>

#include <glm/glm.hpp>

struct CameraKeyframe
{
    float     t;
    glm::vec3 from;
    glm::vec3 at;
    glm::vec3 up;
};

class CameraPath
{
public:
    // False if the file can't be read or has no keyframes
    bool load(const std::string& filePath);

    bool  empty() const    { return m_keys.empty(); }
    float duration() const { return m_keys.empty() ? 0.f : m_keys.back().t; }

    // The camera at `time` seconds, clamped to the first / last keyframe. Path must not be empty.
    CameraKeyframe evaluate(float time) const;

private:
    std::vector<CameraKeyframe> m_keys;   // sorted by t, no two with the same t

    // Inner control points of segment i (keyframe i -> i + 1), for from and at
    struct Segment
    {
        glm::vec3 c1From, c2From;
        glm::vec3 c1At,   c2At;
    };
    std::vector<Segment> m_segments;      // m_keys.size() - 1 entries
};
