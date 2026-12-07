#include "camera/camera.h"
#include <cmath>

// rotationMatrix from Project 5's common/mathutils.h (the rest of that header would clash
// with shared/math.cuh, which defines rt::PI and rt::RAY_OFFSET too)
namespace
{
    // Rotation by `angle` radians about `axis` (any length, not zero), using
    // Rodrigues' formula: R = cos(a) I + (1 - cos(a)) u u^T + sin(a) [u]x
    inline glm::mat3 rotationMatrix(const glm::vec3& axis, float angle)
    {
        const glm::vec3 u = glm::normalize(axis);
        const float c = std::cos(angle);
        const float s = std::sin(angle);
        const float t = 1.f - c;

        // glm is column-major: R[col][row]
        glm::mat3 R;
        R[0][0] = c + t * u.x * u.x;        R[1][0] = t * u.x * u.y - s * u.z;  R[2][0] = t * u.x * u.z + s * u.y;
        R[0][1] = t * u.x * u.y + s * u.z;  R[1][1] = c + t * u.y * u.y;        R[2][1] = t * u.y * u.z - s * u.x;
        R[0][2] = t * u.x * u.z - s * u.y;  R[1][2] = t * u.y * u.z + s * u.x;  R[2][2] = c + t * u.z * u.z;
        return R;
    }
}

Camera::Camera(const SceneCameraData &data)
    : m_pos(data.pos),
    m_look(data.look),
    m_up(data.up)
{
}

void Camera::translate(const glm::vec3& offset)
{
    m_pos += offset;
}

void Camera::rotate(const glm::vec3& axis, float angle)
{
    const glm::vec3 newLook = rotationMatrix(axis, angle) * m_look;

    // Stop just short of looking straight along up, where the view basis breaks down.
    // Checks both the scene's up (used by the renderer's basis) and world up (used by
    // the movement and rotation axes in Realtime).
    const glm::vec3 dir = glm::normalize(newLook);
    const glm::vec3 worldUp(0.f, 1.f, 0.f);
    if (std::abs(glm::dot(dir, glm::normalize(m_up))) > 0.999f ||
        std::abs(glm::dot(dir, worldUp)) > 0.999f)
        return;

    m_look = newLook;
}
