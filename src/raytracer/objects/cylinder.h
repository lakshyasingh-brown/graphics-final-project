#ifndef CYLINDER_H
#define CYLINDER_H

#include "shape.h"

class Cylinder : public Shape
{
public:
    Cylinder();

    virtual std::set<float> get_hits(const Ray &transformed_ray) const override;

    // Returns the normal at a given point on the shape.
    virtual glm::vec3 get_normal_at(const glm::vec3 point) const override;

    // Returns the uv point at a given point on shape.
    virtual glm::vec2 get_uv_at(const glm::vec3 point) const override;

    // Returns the uv gradients for the shape
    virtual std::pair<glm::vec3, glm::vec3> get_partial_uv_partial_p_gradients(const glm::vec3 point) const override;

    virtual glm::vec3 get_partial_normal(const glm::vec3 point, const glm::vec3 partial_P_obj) const override;

    virtual float edge_distance(glm::vec3 p) const override;

private:
    std::tuple<std::optional<float>, std::optional<float>> get_potential_t_for_body(const Ray &transformed_ray) const;
};

#endif // CYLINDER_H
