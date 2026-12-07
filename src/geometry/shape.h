#ifndef SHAPE_H
#define SHAPE_H


#include "filters/raydifferentials.h"
#include "utils/scenedata.h"

class AABB;//forward declared since every Shape has an AABB
class RenderShapeData;//forward declared since intersections store Shape pointers and Shapes return Intersections
class Triangle;


struct Intersection{
    float t;
    glm::vec4 normal_object;
    const RenderShapeData* shape = nullptr;
    const Triangle* triangle = nullptr;
    std::optional<Differentials> differentials;
};

class Intersectable {
public:
    virtual std::optional<Intersection> getIntersection(const glm::vec4& position, const glm::vec4& direction) const = 0;
    virtual ~Intersectable() = default;

};


class RenderShapeData : public Intersectable
{
public:
    RenderShapeData(ScenePrimitive primitive, glm::mat4 ctm);
    using Intersectable::getIntersection;

    virtual glm::vec2 getUV(const glm::vec4& position_world, const glm::vec4& normal_object) const = 0;
    virtual glm::vec3 getTextureCoordinateDerivativeU(const ::glm::vec4& position_object, const glm::vec4& normal_object) const = 0;
    virtual glm::vec3 getTextureCoordinateDerivativeV(const ::glm::vec4& position_object, const glm::vec4& normal_object) const = 0;
    virtual glm::vec3 getSurfaceNormalDerivativeX(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dx) const = 0;
    virtual glm::vec3 getSurfaceNormalDerivativeY(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const = 0;

    const ScenePrimitive& getPrimitive() const;
    const glm::mat4& getCTM() const;
    const glm::mat4& getInvCTM() const;
    virtual AABB getAABB() const;
private:
    ScenePrimitive primitive;
    glm::mat4 ctm; // the cumulative transformation matrix
    glm::mat4 inv_ctm; // the cumulative transformation matrix
};

inline glm::vec4 const convertNormalObjectToWorld(const RenderShapeData& shape, glm::vec4 normal_object) {
    glm::vec3 n3 = glm::normalize(glm::sign(glm::determinant(shape.getCTM())) * glm::transpose(glm::mat3(shape.getInvCTM())) * normal_object);
    return glm::vec4(n3, 0.f);
};


class Sphere : public RenderShapeData
{
public:
    using RenderShapeData::RenderShapeData;
    std::optional<Intersection> getIntersection(const glm::vec4& position, const glm::vec4& direction) const override;
    glm::vec2 getUV(const glm::vec4& position_world, const glm::vec4& normal_object) const override;

    glm::vec3 getTextureCoordinateDerivativeU(const ::glm::vec4& position_object, const glm::vec4& normal_object) const override;
    glm::vec3 getTextureCoordinateDerivativeV(const ::glm::vec4& position_object, const glm::vec4& normal_object) const override;
    glm::vec3 getSurfaceNormalDerivativeX(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dx) const override;
    glm::vec3 getSurfaceNormalDerivativeY(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const override;

};

class Cube : public RenderShapeData
{
public:
    using RenderShapeData::RenderShapeData;
    std::optional<Intersection> getIntersection(const glm::vec4& position, const glm::vec4& direction) const override;
    glm::vec2 getUV(const glm::vec4& position_world, const glm::vec4& normal_object) const override;

    glm::vec3 getTextureCoordinateDerivativeU(const ::glm::vec4& position_object, const glm::vec4& normal_object) const override;
    glm::vec3 getTextureCoordinateDerivativeV(const ::glm::vec4& position_object, const glm::vec4& normal_object) const override;
    glm::vec3 getSurfaceNormalDerivativeX(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dx) const override;
    glm::vec3 getSurfaceNormalDerivativeY(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const override;
};

class Cylinder : public RenderShapeData
{
public:
    using RenderShapeData::RenderShapeData;
    std::optional<Intersection> getIntersection(const glm::vec4& position, const glm::vec4& direction) const override;
    glm::vec2 getUV(const glm::vec4& position_world, const glm::vec4& normal_object) const override;

    glm::vec3 getTextureCoordinateDerivativeU(const ::glm::vec4& position_object, const glm::vec4& normal_object) const override;
    glm::vec3 getTextureCoordinateDerivativeV(const ::glm::vec4& position_object, const glm::vec4& normal_object) const override;
    glm::vec3 getSurfaceNormalDerivativeX(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dx) const override;
    glm::vec3 getSurfaceNormalDerivativeY(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const override;
};


class Cone : public RenderShapeData
{
public:
    using RenderShapeData::RenderShapeData;
    std::optional<Intersection> getIntersection(const glm::vec4& position, const glm::vec4& direction) const override;
    glm::vec2 getUV(const glm::vec4& position_world, const glm::vec4& normal_object) const override;

    glm::vec3 getTextureCoordinateDerivativeU(const ::glm::vec4& position_object, const glm::vec4& normal_object) const override;
    glm::vec3 getTextureCoordinateDerivativeV(const ::glm::vec4& position_object, const glm::vec4& normal_object) const override;
    glm::vec3 getSurfaceNormalDerivativeX(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dx) const override;
    glm::vec3 getSurfaceNormalDerivativeY(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const override;
};


inline const std::optional<float> rayInterPlane(auto p, auto d, int axis, float val){
    if(d[axis] != 0)
        return (val - p[axis])/d[axis];
    else
        return std::nullopt;
}

#endif // SHAPE_H
