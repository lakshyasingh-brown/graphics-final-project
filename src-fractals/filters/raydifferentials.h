#ifndef RAYDIFFERENTIALS_H
#define RAYDIFFERENTIALS_H

#include <glm/glm.hpp>
#include <optional>

struct Intersection;
struct Image;
class RayTracer;
class RayTraceScene;
struct RayDifferentials {
    glm::vec4 dp_dx; //p is the point that has been intersected
    glm::vec4 dd_dx;
    glm::vec4 dp_dy;
    glm::vec4 dd_dy;
};
struct SurfaceDifferentials {
    float du_dx;
    float dv_dx;
    float du_dy;
    float dv_dy;
    glm::vec4 dn_dx;
    glm::vec4 dn_dy;
};

struct Differentials {
    RayDifferentials rds;
    SurfaceDifferentials sds;
    std::optional<glm::vec2> footprints;
};

class raydifferentials
{
public:
    raydifferentials();
};



void setPrimaryRayFootprint (Intersection& i,
                            const glm::vec4 p_world,
                            const glm::vec4 d_world,
                            const RayTracer& rayTracer,
                            const RayTraceScene& scene) ;



void setReflectedRayFootprint( Intersection& i,
                              const glm::vec4 p_out,
                              const glm::vec4 d_out,
                              const Intersection& i_in,
                              const glm::vec4 normal,
                              const glm::vec4 p_in,
                              const glm::vec4 d_in,
                              const RayTracer& rayTracer,
                              const RayTraceScene& scene) ;


void setRefractedRayFootprint(Intersection& i,
                              const glm::vec4 p_out,
                              const glm::vec4 d_out,
                              const Intersection& i_in,
                              const glm::vec4 normal,
                              const glm::vec4 p_in,
                              const glm::vec4 d_in,
                              const RayTracer& rayTracer,
                              const RayTraceScene& scene, float eta) ;





#endif // RAYDIFFERENTIALS_H
