#pragma once

#include <glm/glm.hpp>
#include "scene/scenedata.h"

// The free-flying camera for the live viewer (from Project 5): just a position, a look
// direction and an up vector. The renderer builds its own basis from these in setCamera().
class Camera
{
public:
    explicit Camera(const SceneCameraData &data);

    const glm::vec3& getPosition() const { return m_pos; }
    const glm::vec3& getLook() const     { return m_look; }
    const glm::vec3& getUp() const       { return m_up; }

    // Movement
    void translate(const glm::vec3& offset);
    void rotate(const glm::vec3& axis, float angle);   // turns the look direction

private:
    glm::vec3 m_pos;
    glm::vec3 m_look;
    glm::vec3 m_up;
};
