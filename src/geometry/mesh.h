#ifndef MESH_H
#define MESH_H
#include "shape.h"
#include "aabb.h"


class Triangle : public Intersectable
{
public:
    Triangle (glm::vec3& v1, glm::vec3& v2, glm::vec3& v3, glm::vec3& n1, glm::vec3& n2, glm::vec3& n3);
    std::optional<Intersection> getIntersection(const glm::vec4& position, const glm::vec4& direction) const override;
    glm::vec4 getNormal() const;
    AABB getAABB() const;

private:
    glm::vec3& v1;
    glm::vec3& v2;
    glm::vec3& v3;
    glm::vec3& n1;
    glm::vec3& n2;
    glm::vec3& n3;
};

class Mesh : public RenderShapeData
{
public:
    Mesh(ScenePrimitive primitive, glm::mat4 ctm);

    std::optional<Intersection> getIntersection(const glm::vec4& position, const glm::vec4& direction) const override;
    AABB getAABB() const override;
    glm::vec2 getUV(const glm::vec4& position_world, const glm::vec4& normal_object) const override;
    glm::vec3 getTextureCoordinateDerivativeU(const ::glm::vec4& position_world, const glm::vec4& normal_object) const override;
    glm::vec3 getTextureCoordinateDerivativeV(const ::glm::vec4& position_world, const glm::vec4& normal_object) const override;

    glm::vec3 getSurfaceNormalDerivativeX(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dx) const override;
    glm::vec3 getSurfaceNormalDerivativeY(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const override;

private:
    std::vector<Triangle> triangles;
    std::vector<glm::vec3> vertices;
    std::vector<glm::vec3> normals;
    std::unique_ptr<AABB> rootAABB;
    void loadMesh();
};

#endif // MESH_H
