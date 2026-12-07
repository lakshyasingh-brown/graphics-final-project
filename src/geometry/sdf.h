#ifndef SDF_H
#define SDF_H
#include "shape.h"

#include <atomic>
inline std::atomic<long long> g_totalSteps{0};
inline std::atomic<long long> g_totalRays{0};
inline std::atomic<long long> g_misses{0};
inline std::atomic<long long> g_hits{0};

inline float sdBox(glm::vec3 p, glm::vec3 b){
    glm::vec3 q = glm::abs(p) - b;
    return glm::length(glm::max(q,glm::vec3(0.f))) + glm::min(glm::max(q.x, glm::max(q.y,q.z)), 0.f);

}

struct OrbitSample{
    float distance;
    glm::vec4 orbit_trap;

};
class SDF
{
public:
    virtual glm::vec4 normalAt(glm::vec3 p) const;
    virtual float sdf(glm::vec3 v) const = 0;
    virtual ~SDF() = default;
    void setEfficient(bool e) {this->efficient = e;}
protected:
    std::optional<Intersection> sphereTrace(const RenderShapeData& shape, const glm::vec4& eye_world, const glm::vec4& d_world) const ;
    std::optional<Intersection> rayMarch(const RenderShapeData& shape, const glm::vec4& eye_world, const glm::vec4& d_world) const ;
private:
    bool efficient = false;
};


class SphereSDF : public Sphere, public SDF
{
public:
    using Sphere::Sphere;
    float sdf(glm::vec3 v) const override;
    std::optional<Intersection> getIntersection(const glm::vec4& eye_world, const glm::vec4& d_world) const override {
        return sphereTrace(*this, eye_world, d_world);
    };
    glm::vec4 normalAt(glm::vec3 p) const override;

};
class ConeSDF : public Cone, public SDF
{
public:
    using Cone::Cone;
    float sdf(glm::vec3 v) const override;
    std::optional<Intersection> getIntersection(const glm::vec4& eye_world, const glm::vec4& d_world) const override {
        return sphereTrace(*this, eye_world, d_world);
    };
    glm::vec4 normalAt(glm::vec3 p) const override;
};
class CylinderSDF : public Cylinder, public SDF
{
public:
    using Cylinder::Cylinder;
    float sdf(glm::vec3 v) const override;
    std::optional<Intersection> getIntersection(const glm::vec4& eye_world, const glm::vec4& d_world) const override {
        return sphereTrace(*this, eye_world, d_world);
    };
    glm::vec4 normalAt(glm::vec3 p) const override;
};
class CubeSDF : public Cube, public SDF
{
public:
    using Cube::Cube;
    float sdf(glm::vec3 v) const override;
    std::optional<Intersection> getIntersection(const glm::vec4& eye_world, const glm::vec4& d_world) const override {
        return sphereTrace(*this, eye_world, d_world);
    };
    glm::vec4 normalAt(glm::vec3 p) const override;

};

class Mandelbulb : public SDF, public RenderShapeData {
public:
    using RenderShapeData::RenderShapeData;
    float sdf(glm::vec3 v) const override;
    glm::vec3 getColorAt(glm::vec3 p_world) const;
    std::optional<Intersection> getIntersection(const glm::vec4& eye_world, const glm::vec4& d_world) const override {
        return sphereTrace(*this, eye_world, d_world);
    };

    glm::vec2 getUV(const glm::vec4& position_world, const glm::vec4& normal_object) const override;

    glm::vec3 getTextureCoordinateDerivativeU(const ::glm::vec4& position_object, const glm::vec4& normal_object) const override;
    glm::vec3 getTextureCoordinateDerivativeV(const ::glm::vec4& position_object, const glm::vec4& normal_object) const override;
    glm::vec3 getSurfaceNormalDerivativeX(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dx) const override;
    glm::vec3 getSurfaceNormalDerivativeY(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const override;
private:
    OrbitSample findSample(glm::vec3 p) const;

};




class MengerSponge : public SDF, public RenderShapeData {
public:
    using RenderShapeData::RenderShapeData;
    float sdf(glm::vec3 v) const override;
    std::optional<Intersection> getIntersection(const glm::vec4& eye_world, const glm::vec4& d_world) const override {
        return sphereTrace(*this, eye_world, d_world);
    };

    glm::vec2 getUV(const glm::vec4& position_world, const glm::vec4& normal_object) const override;

    glm::vec3 getTextureCoordinateDerivativeU(const ::glm::vec4& position_object, const glm::vec4& normal_object) const override;
    glm::vec3 getTextureCoordinateDerivativeV(const ::glm::vec4& position_object, const glm::vec4& normal_object) const override;
    glm::vec3 getSurfaceNormalDerivativeX(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dx) const override;
    glm::vec3 getSurfaceNormalDerivativeY(const ::glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const override;

};



#endif
