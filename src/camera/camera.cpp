#include <stdexcept>
#include "camera.h"
#include "utils/ray.h"
#include "utils/scenedata.h"

Camera::Camera(SceneCameraData camera_data, float window_width, float window_height)
{
    // Recall homgeneous cords
    // 0 => dir
    // 1 => point
    // pos == point (can be translated)
    // look and up dir (0)

    // Storing the view matrix and inverse view matrix

    // u,v,w occur in 3 dimen. Calculate them
    glm::vec3 look_3 = glm::vec3(camera_data.look);
    glm::vec3 up_3 = glm::vec3(camera_data.up);

    glm::vec3 w = -look_3 / glm::length(look_3);
    glm::vec3 v_prime = up_3 - (glm::dot(up_3, w)) * w;
    glm::vec3 v = v_prime / glm::length(v_prime);

    glm::vec3 u = glm::cross(v, w);

    // Come up with your translation matrix ...
    glm::vec4 translate_col_1(1, 0, 0, 0);
    glm::vec4 translate_col_2(0, 1, 0, 0);
    glm::vec4 translate_col_3(0, 0, 1, 0);
    glm::vec4 translate_col_4(-camera_data.pos[0], -camera_data.pos[1], -camera_data.pos[2], 1);

    glm::mat4 translate_matrix(translate_col_1, translate_col_2, translate_col_3, translate_col_4);

    // Come up with your rotation matrix
    glm::vec4 rotate_col_1(u[0], v[0], w[0], 0);
    glm::vec4 rotate_col_2(u[1], v[1], w[1], 0);
    glm::vec4 rotate_col_3(u[2], v[2], w[2], 0);
    glm::vec4 rotate_col_4(0, 0, 0, 1);

    glm::mat4 rotate_matrix(rotate_col_1, rotate_col_2, rotate_col_3, rotate_col_4);

    // View Matrix: M_rotate * M_ translate
    view_matrix_ = rotate_matrix * translate_matrix;
    inverse_view_matrix_ = glm::inverse(view_matrix_);

    // Aspect Ratio: Width/Height
    aspect_ratio_ = window_width / window_height;

    // Store window width and height for ray tracing purposes ...
    image_width_ = window_width;
    image_height_ = window_height;

    // Store height angle for ray tracing purposes ...
    height_angle_ = camera_data.heightAngle;

    // Storing for Depth of Field purposes
    aperture_ = camera_data.aperture;
    focal_length_ = camera_data.focalLength;

    // Compute the plane width and height from height andle and aspect ratio
    // V = 2*k * tan(height_angle/2) <= SOH CAH TOA esque
    V_plane_height = 2 * k_depth_ * std::tan(height_angle_ / 2.0);
    U_plane_width = V_plane_height * aspect_ratio_;

    // Partial d(dir)/d(x)
    // negative to flip vertical dir so things are up right..
    partial_d_partial_x_per_pixel_ = (U_plane_width / image_width_) * u;
    partial_d_partial_y_per_pixel_ = -(V_plane_height / image_height_) * v;
}

glm::mat4 Camera::getViewMatrix() const
{
    // Optional TODO: implement the getter or make your own design
    return view_matrix_;
}

glm::mat4 Camera::getInverseViewMatrix() const
{
    return inverse_view_matrix_;
}

float Camera::getAspectRatio() const
{
    // Optional TODO: implement the getter or make your own design
    return aspect_ratio_;
}

float Camera::getHeightAngle() const
{
    // Optional TODO: implement the getter or make your own design
    return height_angle_;
}

float Camera::getFocalLength() const
{
    return focal_length_;
}

float Camera::getAperture() const
{
    return aperture_;
}

Ray Camera::getRayInWorldCoordForPixel(int row, int col, glm::vec2 pixel_ray_offset) const
{

    // Take to "center" => +0.5, or the position by adding its offset
    // then, divide by width and height respectively that's 0-1 normalization.
    // Then the subtraction of 0.5 is to take it to the range (-0.5, 0.5)
    float x = (col + pixel_ray_offset.x) / image_width_ - 0.5;
    float y = (row + pixel_ray_offset.y) / image_height_ - 0.5;

    // Flip y because of top left pos and grows downwards ...
    y *= -1;

    // Construct this by multiplyung x by the width and
    // y by height, then it's just negative depth since it's along
    // -z axis.
    glm::vec4 uvk_ray_dir{U_plane_width * x, V_plane_height * y, -k_depth_, 0};

    // (Pos, dir) in camera space
    // Ray is typically  (eye, uvk_ray_dir) but all these are in camera space,
    // so we send them to world space ...
    return Ray{inverse_view_matrix_ * eye, inverse_view_matrix_ * uvk_ray_dir};
}

RayDifferentials Camera::getRayDifferentials(int samples_per_side) const
{

    return RayDifferentials{glm::vec3(0),
                            glm::vec3(0),
                            partial_d_partial_x_per_pixel_ / (float)samples_per_side,
                            partial_d_partial_y_per_pixel_ / (float)samples_per_side};
}