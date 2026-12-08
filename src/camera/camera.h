#pragma once

#include <glm/glm.hpp>

// A class representing a virtual camera.

// Feel free to make your own design choices for Camera class, the functions below are all optional / for your convenience.
// You can either implement and use these getters, or make your own design.
// If you decide to make your own design, feel free to delete these as TAs won't rely on them to grade your assignments.
struct SceneCameraData;
struct Ray;
struct RayDifferentials;

class Camera
{
public:
    Camera(SceneCameraData camera_data, float window_width, float window_height);

    // Returns the view matrix for the current camera settings.
    // You might also want to define another function that return the inverse of the view matrix.
    glm::mat4 getViewMatrix() const;

    glm::mat4 getInverseViewMatrix() const;

    // Returns the aspect ratio of the camera.
    float getAspectRatio() const;

    // Returns the height angle of the camera in RADIANS.
    float getHeightAngle() const;

    // Returns the focal length of this camera.
    // This is for the depth of field extra-credit feature only;
    // You can ignore if you are not attempting to implement depth of field.
    float getFocalLength() const;

    // Returns the focal length of this camera.
    // This is for the depth of field extra-credit feature only;
    // You can ignore if you are not attempting to implement depth of field.
    float getAperture() const;

    // introducing glm::vec2 `pixel_ray_offset` to tell us how to offset this ray within
    // a pixel. In the case where we send multiple rays we varying this offset. However, when
    // we're sending a single ray, the offset will be at the center (0.5,0.5).
    // Offset points range from [0-1).
    Ray getRayInWorldCoordForPixel(int row, int col, glm::vec2 pixel_ray_offset) const;

    // Returns the ray differentials for each pixel on the
    // image plane. Ray differentials in general tell us how
    // many texels a pixel covers ...
    RayDifferentials getRayDifferentials(int samples_per_side) const;

private:
    glm::mat4 view_matrix_;
    glm::mat4 inverse_view_matrix_;
    float height_angle_;
    float aspect_ratio_;

    float image_width_;
    float image_height_;

    float U_plane_width;
    float V_plane_height;

    float k_depth_ = 1;

    // lens radius; if 0, then pinhole
    float aperture_ = 0.f;

    // distance from the eye to the plane
    // simulates focus
    float focal_length_ = 1.f;

    // which is origin(0,0,0,1)
    glm::vec4 eye{0, 0, 0, 1};

    // STUFF FOR ANTIALIASING
    glm::vec3 partial_d_partial_x_per_pixel_;
    glm::vec3 partial_d_partial_y_per_pixel_;
};
