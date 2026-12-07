#include <stdexcept>
#include "camera.h"
#include <glm/gtx/transform.hpp>



glm::mat4 computeViewMatrix(auto m_data)  {
    // Optional TODO: implement the getter or make your own design
    auto t = glm::translate(-glm::vec3(m_data.pos));

    auto w = glm::normalize(-glm::vec3(m_data.look));
    auto v = glm::normalize(glm::vec3(m_data.up) - glm::dot(glm::vec3(m_data.up), w) * w);
    auto u = glm::cross(v,w);

    auto col1 = glm::vec4(u.x, v.x, w.x, 0.0f);
    auto col2 = glm::vec4(u.y, v.y, w.y, 0.0f);
    auto col3 = glm::vec4(u.z, v.z, w.z, 0.0f);
    auto col4 = glm::vec4(0.0f,0.0f,0.0f,1.0f);

    return glm::mat4(col1,col2,col3,col4) * t;
}

Camera::Camera(int& height, int& width, const SceneCameraData& cameraData):
    m_data(cameraData),
    m_height(height),
    m_width(width)
{
    m_viewmatrix= computeViewMatrix(m_data);
    m_invviewmatrix= glm::inverse(m_viewmatrix);
}
const glm::mat4& Camera::getViewMatrix() const {
    return this->m_viewmatrix;
}

const glm::mat4& Camera::getInvViewMatrix() const {
    return this->m_invviewmatrix;
}


float Camera::getAspectRatio() const {
    // Optional TODO: implement the getter or make your own design
    //TODO. Need to figure out how this information gets stored
    return static_cast<float>(this->m_width)/this->m_height;
}

float Camera::getHeightAngle() const {
    return this->m_data.heightAngle;
}

float Camera::getFocalLength() const {
    return this->m_data.focalLength;
}

float Camera::getAperture() const {
    return this->m_data.aperture;
}

