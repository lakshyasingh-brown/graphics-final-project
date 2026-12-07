#include "raydifferentials.h"
#include "geometry/shape.h"
#include "raytracer/raytracer.h"
#include "raytracer/raytracescene.h"
#include "utils/imagereader.h"



//    glm::vec3 getSurfaceNormalDerivativeU(const ::glm::vec4& position_world, const glm::vec4& normal_object) const override;
//    glm::vec3 getSurfaceNormalDerivativeV(const ::glm::vec4& position_world, const glm::vec4& normal_object) const override;



//N = normalize(P)
glm::vec3 Sphere::getSurfaceNormalDerivativeX(const glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dx) const{
    return dp_dx/.5f;
}
glm::vec3 Sphere::getSurfaceNormalDerivativeY(const glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const{
    return dp_dy/.5f;
}
// N = (x, (.5-y)/4, z, 0.f))
glm::vec3 Cone::getSurfaceNormalDerivativeX(const glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dx) const{
    if(normal_object.y == -1.f)
        return glm::vec3(0.f);
    return glm::vec3(dp_dx.x, -dp_dx.y/4.f, dp_dx.z);

}
glm::vec3 Cone::getSurfaceNormalDerivativeY(const glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const{
    if(normal_object.y == -1.f)
        return glm::vec3(0.f);
    return glm::vec3(dp_dy.x, -dp_dy.y/4.f, dp_dy.z);
}
glm::vec3 Cylinder::getSurfaceNormalDerivativeX(const glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dx) const{
    if(std::fabs(normal_object.y) == 1.f)
        return glm::vec3(0.f);
    return glm::vec3(dp_dx.x, 0, dp_dx.z);

}
glm::vec3 Cylinder::getSurfaceNormalDerivativeY(const glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const{
    if(std::fabs(normal_object.y) == 1.f)
        return glm::vec3(0.f);
    return glm::vec3(dp_dy.x, 0, dp_dy.z);
}
glm::vec3 Cube::getSurfaceNormalDerivativeX(const glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const{
    return glm::vec3(0.f);
}
glm::vec3 Cube::getSurfaceNormalDerivativeY(const glm::vec4& position_object, const glm::vec4& normal_object, const glm::vec4& dp_dy) const{
    return glm::vec3(0.f);
}




void setPrimaryRayFootprint (Intersection& i,
                            const glm::vec4 p_world,
                            const glm::vec4 d_world,
                            const RayTracer& rayTracer,
                            const RayTraceScene& scene)  {

    //need to make error resistant. Right now doesn't check if it successfully found anything. Assumes it found it.

    float k = scene.getCamera().getFocalLength();

    float V = 2*k*std::tan((scene.getCamera().getHeightAngle())/2);
    float U = scene.getCamera().getAspectRatio() * V; // U/V = W/H -> U = W/H * V

    float dx = rayTracer.getConfig().enableSuperSample ?
                   U /(float(scene.width()) * std::sqrt(rayTracer.getConfig().samplesPerPixel)) :
                   U /float(scene.width());


    float dy = rayTracer.getConfig().enableSuperSample ?
                   V /(float(scene.height()) * std::sqrt(rayTracer.getConfig().samplesPerPixel)) :
                   V /float(scene.height());


    glm::vec4 dd_dx = scene.getCamera().getInvViewMatrix()[0];//u
    glm::vec4 dnormd_dx = (dd_dx * glm::dot(d_world, d_world) - d_world * glm::dot(d_world, dd_dx))
                          / glm::pow(glm::dot(d_world,d_world), 3.f/2.f); ;
    glm::vec4 surface_normal_world = convertNormalObjectToWorld(*i.shape, i.normal_object);
    float par_t_intersect_par_x = -glm::dot(surface_normal_world, i.t * dnormd_dx)
                                  /(glm::dot(surface_normal_world, glm::normalize(d_world)));
    glm::vec4 dp_intersect_dx = i.t * dnormd_dx
                                + par_t_intersect_par_x * glm::normalize(d_world);



    glm::vec4 hitpoint_world = p_world + i.t * glm::normalize(d_world);
    glm::vec4 hitpoint_object =  i.shape->getInvCTM() * hitpoint_world;

    glm::vec4 par_u_par_p = glm::vec4(i.shape->getTextureCoordinateDerivativeU(hitpoint_object, i.normal_object), 0.f);
    float par_u_par_x = glm::dot(par_u_par_p, i.shape->getInvCTM() * dp_intersect_dx);


    glm::vec4 par_v_par_p = glm::vec4(i.shape->getTextureCoordinateDerivativeV(hitpoint_object, i.normal_object), 0.f);
    float par_v_par_x = glm::dot(par_v_par_p , i.shape->getInvCTM() * dp_intersect_dx);





    glm::vec4 par_d_par_y = scene.getCamera().getInvViewMatrix()[1];//v
    glm::vec4 par_normd_par_y = (par_d_par_y * glm::dot(d_world, d_world) - d_world * glm::dot(d_world, par_d_par_y))
                                / glm::pow(glm::dot(d_world,d_world), 3.f/2.f); ;
    float par_t_intersect_par_y = -glm::dot(surface_normal_world, i.t * par_normd_par_y)
                                  /(glm::dot(surface_normal_world, glm::normalize(d_world)));
    glm::vec4 par_p_par_y_world = i.t * par_normd_par_y
                                  + par_t_intersect_par_y * glm::normalize(d_world);

    float par_u_par_y = glm::dot(par_u_par_p, i.shape->getInvCTM() * par_p_par_y_world);
    float par_v_par_y  = glm::dot(par_v_par_p , i.shape->getInvCTM() * par_p_par_y_world);

    glm::vec4 dp_dx_object =  i.shape->getInvCTM() * dp_intersect_dx;
    glm::vec4 dp_dy_object =  i.shape->getInvCTM() * par_p_par_y_world;



    auto dn_dx_object = glm::vec4(i.shape->getSurfaceNormalDerivativeX(hitpoint_object, i.normal_object, dp_dx_object), 0.f);

    auto dn_dy_object = glm::vec4(i.shape->getSurfaceNormalDerivativeY(hitpoint_object, i.normal_object, dp_dy_object), 0.f);
    //n_world = convertNormalToWorld(n_object)

    //dn_world/dx = d_convertNormalObjectToWorld(n_object)/dx
    //convertNormalObjectToWorld = n'/|n'|
    //n ' = sign(det(CTM) *  (CTM^-1)^(t) * n_o
    /*Therefore d_convertNormalObj.../dx =
     *
     *(n' dot n') - n' * n' dot dn'_dx / (n' dot n') ^ (3/2)
     * and dn'_dx = sign(det(CTM) *  (CTM^-1)^(t) * dn_o/dx


    (par_d_par_y * glm::dot(d_world, d_world) - d_world * glm::dot(d_world, par_d_par_y))
                                / glm::pow(glm::dot(d_world,d_world), 3.f/2.f); ;

*/    auto M = glm::sign(glm::determinant(i.shape->getCTM()))
             * glm::transpose(glm::mat3(i.shape->getInvCTM()));


    glm::vec4 n_world_unnormalized = glm::vec4( M * glm::vec3(i.normal_object) , 0.f);
    glm::vec4 dn_world_unnormalized_dx =  glm::vec4(M * glm::vec3(dn_dx_object) , 0.f);
    glm::vec4 dn_world_unnormalized_dy =  glm::vec4(M * glm::vec3(dn_dy_object) , 0.f);    auto dn_dx = (dn_world_unnormalized_dx * glm::dot(n_world_unnormalized, n_world_unnormalized) -
                  n_world_unnormalized * glm::dot(n_world_unnormalized, dn_world_unnormalized_dx) )
                     / glm::pow(glm::dot(n_world_unnormalized, n_world_unnormalized),3.f/2.f);

    auto dn_dy = (dn_world_unnormalized_dy * glm::dot(n_world_unnormalized, n_world_unnormalized) -
                  n_world_unnormalized * glm::dot(n_world_unnormalized, dn_world_unnormalized_dy) )
                     / glm::pow(glm::dot(n_world_unnormalized, n_world_unnormalized),3.f/2.f);






    RayDifferentials rds = RayDifferentials{dp_intersect_dx, dnormd_dx, par_p_par_y_world, par_normd_par_y};
    SurfaceDifferentials sds = SurfaceDifferentials{par_u_par_x, par_v_par_x, par_u_par_y, par_v_par_y, dn_dx, dn_dy};

    const auto& textureMap = i.shape->getPrimitive().material.textureMap;
    std::optional<glm::vec2> footprint = std::nullopt;
    if(textureMap.isUsed){
        const auto& original = scene.getRenderData().textures.find(textureMap.filename)->second;
        auto w = original.width;
        auto h = original.height;
        float par_s_par_u = textureMap.repeatU * w;
        float par_s_par_x = par_s_par_u * par_u_par_x;
        float par_t_par_v = -textureMap.repeatV * h;
        float par_t_par_x = par_t_par_v *  par_v_par_x;
        glm::vec2 parstparx = glm::vec2(par_s_par_x*dx, par_t_par_x*dx);

        float par_s_par_y = par_s_par_u * par_u_par_y;
        float par_t_par_y = par_t_par_v * par_v_par_y;

        glm::vec2 parstpary = glm::vec2(par_s_par_y*dy, par_t_par_y*dy);
        float X = glm::length(parstparx);
        float Y = glm::length(parstpary);
        footprint = glm::vec2(X,Y);
    }



    i.differentials =  Differentials{rds, sds, footprint};

}



void setReflectedRayFootprint(Intersection& i,
                              const glm::vec4 p_out,
                              const glm::vec4 d_out,
                              const Intersection& i_in,
                              const glm::vec4 normal,
                              const glm::vec4 p_in,
                              const glm::vec4 d_in,
                              const RayTracer& rayTracer,
                              const RayTraceScene& scene)  {

    float k = scene.getCamera().getFocalLength();

    float V = 2*k*std::tan((scene.getCamera().getHeightAngle())/2);
    float U = scene.getCamera().getAspectRatio() * V; // U/V = W/H -> U = W/H * V

    float dx = rayTracer.getConfig().enableSuperSample ?
                   U /(float(scene.width()) * std::sqrt(rayTracer.getConfig().samplesPerPixel)) :
                   U /float(scene.width());


    float dy = rayTracer.getConfig().enableSuperSample ?
                   V /(float(scene.height()) * std::sqrt(rayTracer.getConfig().samplesPerPixel)) :
                   V /float(scene.height());



    ////////////// reflection x
    // d = d in - 2 (d in dot N) dot N
    const auto& priorDifferentials = i_in.differentials;
    const auto& priorRayDifferentials = priorDifferentials->rds;
    const auto& priorSurfaceDifferentials = priorDifferentials->sds;



    glm::vec4 ddin_dx = priorRayDifferentials.dd_dx;
    glm::vec4 dpin_dx = priorRayDifferentials.dp_dx;

    //    glm::vec4 dnin_dx = dndu * priorSurfaceDifferentials.du_dx + dndv * priorSurfaceDifferentials.dv_dx;
    glm::vec4 dnin_dx = priorSurfaceDifferentials.dn_dx;

    float dndotd_dx = glm::dot(ddin_dx, normal) + glm::dot(d_in, dnin_dx);
    glm::vec4 dd_dx = ddin_dx -  (2.f * (glm::dot(d_in, normal) * dnin_dx + dndotd_dx * normal));

    glm::vec4 surface_normal_world = convertNormalObjectToWorld(*i.shape, i.normal_object);
    float par_t_intersect_par_x = -glm::dot(surface_normal_world, (dpin_dx+ i.t * dd_dx))
                                  /(glm::dot(surface_normal_world, glm::normalize(d_out)));

    //p' = p + t' d'
    //p here is p_0 + t_0 d_0
    //the derivative of this with respect to x was calculated in the differential computation
    glm::vec4 dp_intersect_dx = dpin_dx + i.t * dd_dx + par_t_intersect_par_x * glm::normalize(d_out);



    ////////////
    /// \brief du_dp
    ///
    glm::vec4 hitpoint_world = p_out + i.t * d_out;
    glm::vec4 hitpoint_object =  i.shape->getInvCTM() * hitpoint_world;

    glm::vec4 du_dp = glm::vec4(i.shape->getTextureCoordinateDerivativeU(hitpoint_object, i.normal_object), 0.f);
    float du_dx  = glm::dot(du_dp, i.shape->getInvCTM() * dp_intersect_dx);


    glm::vec4 dv_dp = glm::vec4(i.shape->getTextureCoordinateDerivativeV(hitpoint_object, i.normal_object), 0.f);
    float dv_dx  = glm::dot(dv_dp, i.shape->getInvCTM() * dp_intersect_dx);




    /////////
    //reflection y
    glm::vec4 ddin_dy = priorRayDifferentials.dd_dy;
    glm::vec4 dpin_dy = priorRayDifferentials.dp_dy;


    //  glm::vec4 dnin_dy  = dndu * priorSurfaceDifferentials.du_dy + dndv * priorSurfaceDifferentials.dv_dy;

    glm::vec4 dnin_dy = priorSurfaceDifferentials.dn_dy;

    float dndotd_dy= glm::dot(ddin_dy, normal) + glm::dot(d_in, dnin_dy);
    glm::vec4 dd_dy = ddin_dy -  (2.f * (glm::dot(d_in, normal) * dnin_dy + dndotd_dy * normal));


    float par_t_intersect_par_y = -glm::dot(surface_normal_world, (dpin_dy+ i.t * dd_dy))
                                  /(glm::dot(surface_normal_world, glm::normalize(d_out)));

    glm::vec4 dp_intersect_dy = dpin_dy + i.t * dd_dy + par_t_intersect_par_y * glm::normalize(d_out);



    ////////////

    //old `

    float du_dy  = glm::dot(du_dp, i.shape->getInvCTM() * dp_intersect_dy);
    float dv_dy  = glm::dot(dv_dp, i.shape->getInvCTM() * dp_intersect_dy);


    glm::vec4 dp_dx_object =  i.shape->getInvCTM() * dp_intersect_dx;
    glm::vec4 dp_dy_object =  i.shape->getInvCTM() * dp_intersect_dy;

    auto dn_dx_object = glm::vec4(i.shape->getSurfaceNormalDerivativeX(hitpoint_object, i.normal_object, dp_dx_object), 0.f);

    auto dn_dy_object = glm::vec4(i.shape->getSurfaceNormalDerivativeY(hitpoint_object, i.normal_object, dp_dy_object), 0.f);
    //n_world = convertNormalToWorld(n_object)

    //dn_world/dx = d_convertNormalObjectToWorld(n_object)/dx
    //convertNormalObjectToWorld = n'/|n'|
    //n ' = sign(det(CTM) *  (CTM^-1)^(t) * n_o
    /*Therefore d_convertNormalObj.../dx =
     *
     * (dn'_dx * (n' dot n') - n' * n' dot dn'_dx) / (n' dot n') ^ (3/2)
     * and dn'_dx = sign(det(CTM) *  (CTM^-1)^(t) * dn_o/dx


    (par_d_par_y * glm::dot(d_world, d_world) - d_world * glm::dot(d_world, par_d_par_y))
                                / glm::pow(glm::dot(d_world,d_world), 3.f/2.f); ;

*/
    auto M = glm::sign(glm::determinant(i.shape->getCTM()))
             * glm::transpose(glm::mat3(i.shape->getInvCTM()));


    glm::vec4 n_world_unnormalized = glm::vec4( M * glm::vec3(i.normal_object) , 0.f);
    glm::vec4 dn_world_unnormalized_dx =  glm::vec4(M * glm::vec3(dn_dx_object) , 0.f);
    glm::vec4 dn_world_unnormalized_dy =  glm::vec4(M * glm::vec3(dn_dy_object) , 0.f);


    auto dn_dx = (dn_world_unnormalized_dx * glm::dot(n_world_unnormalized, n_world_unnormalized) -
                  n_world_unnormalized * glm::dot(n_world_unnormalized, dn_world_unnormalized_dx) )
                     / glm::pow(glm::dot(n_world_unnormalized, n_world_unnormalized),3.f/2.f);

    auto dn_dy = (dn_world_unnormalized_dy * glm::dot(n_world_unnormalized, n_world_unnormalized) -
                  n_world_unnormalized * glm::dot(n_world_unnormalized, dn_world_unnormalized_dy) )
                     / glm::pow(glm::dot(n_world_unnormalized, n_world_unnormalized),3.f/2.f);

    RayDifferentials rds = RayDifferentials{dp_intersect_dx, dd_dx, dp_intersect_dy, dd_dy};
    SurfaceDifferentials sds = SurfaceDifferentials{du_dx, dv_dx, du_dy, dv_dy, dn_dx, dn_dy};



    const auto& textureMap = i.shape->getPrimitive().material.textureMap;
    std::optional<glm::vec2> footprint = std::nullopt;
    if(textureMap.isUsed){
        const auto& original = scene.getRenderData().textures.find(textureMap.filename)->second;
        auto w = original.width;
        auto h = original.height;
        float par_s_par_u = textureMap.repeatU * w;
        float par_s_par_x = par_s_par_u * du_dx;
        float par_t_par_v = -textureMap.repeatV * h;
        float par_t_par_x = par_t_par_v *  dv_dx;
        glm::vec2 parstparx = glm::vec2(par_s_par_x*dx, par_t_par_x*dx);

        float par_s_par_y = par_s_par_u * du_dy;
        float par_t_par_y = par_t_par_v * dv_dy;

        glm::vec2 parstpary = glm::vec2(par_s_par_y*dy, par_t_par_y*dy);
        float X = glm::length(parstparx);
        float Y = glm::length(parstpary);
        footprint = glm::vec2(X,Y);
    }


    i.differentials = Differentials{rds,sds,footprint};


}


void setRefractedRayFootprint(Intersection& i,
                              const glm::vec4 p_out,
                              const glm::vec4 d_out,
                              const Intersection& i_in,
                              const glm::vec4 normal,
                              const glm::vec4 p_in,
                              const glm::vec4 d_in,
                              const RayTracer& rayTracer,
                              const RayTraceScene& scene, float eta)  {

    float k = scene.getCamera().getFocalLength();

    float V = 2*k*std::tan((scene.getCamera().getHeightAngle())/2);
    float U = scene.getCamera().getAspectRatio() * V; // U/V = W/H -> U = W/H * V

    float dx = rayTracer.getConfig().enableSuperSample ?
                   U /(float(scene.width()) * std::sqrt(rayTracer.getConfig().samplesPerPixel)) :
                   U /float(scene.width());


    float dy = rayTracer.getConfig().enableSuperSample ?
                   V /(float(scene.height()) * std::sqrt(rayTracer.getConfig().samplesPerPixel)) :
                   V /float(scene.height());



    ////////////// reflection x
    // d = d in - 2 (d in dot N) dot N
    const auto& priorDifferentials = i_in.differentials;
    const auto& priorRayDifferentials = priorDifferentials->rds;
    const auto& priorSurfaceDifferentials = priorDifferentials->sds;



    glm::vec4 ddin_dx = priorRayDifferentials.dd_dx;
    glm::vec4 dpin_dx = priorRayDifferentials.dp_dx;

    //    glm::vec4 dnin_dx = dndu * priorSurfaceDifferentials.du_dx + dndv * priorSurfaceDifferentials.dv_dx;
    float flip_coeff = glm::dot(convertNormalObjectToWorld(*i_in.shape, i_in.normal_object),normal) < 0.f ? 1.0f : -1.0f;
    glm::vec4 dnin_dx = flip_coeff * priorSurfaceDifferentials.dn_dx;


    float dndotd_dx = glm::dot(ddin_dx, normal) + glm::dot(d_in, dnin_dx);
    float mu = eta * glm::dot(glm::normalize(d_in), normal) - glm::dot(glm::normalize(d_out),normal);
    auto dmu_dx = (eta - (eta*eta* glm::dot(glm::normalize(d_in), normal))/(glm::dot(glm::normalize(d_out), normal))) * dndotd_dx;

    glm::vec4 dd_dx = eta * ddin_dx - (mu * dnin_dx + dmu_dx * normal);

    glm::vec4 surface_normal_world = convertNormalObjectToWorld(*i.shape, i.normal_object);

    float par_t_intersect_par_x = -glm::dot(surface_normal_world, (dpin_dx+ i.t * dd_dx))
                                  /(glm::dot(surface_normal_world, glm::normalize(d_out)));

    //p' = p + t' d'
    //p here is p_0 + t_0 d_0
    //the derivative of this with respect to x was calculated in the differential computation
    glm::vec4 dp_intersect_dx = dpin_dx + i.t * dd_dx + par_t_intersect_par_x * glm::normalize(d_out);


    /////////
    //reflection y
    glm::vec4 ddin_dy = priorRayDifferentials.dd_dy;
    glm::vec4 dpin_dy = priorRayDifferentials.dp_dy;


    glm::vec4 dnin_dy = flip_coeff * priorSurfaceDifferentials.dn_dy;

    float dndotd_dy = glm::dot(ddin_dy, normal) + glm::dot(d_in, dnin_dy);
    auto dmu_dy = (eta - (eta*eta* glm::dot(glm::normalize(d_in), normal))/(glm::dot(glm::normalize(d_out), normal))) * dndotd_dy;

    glm::vec4 dd_dy = eta * ddin_dy - (mu * dnin_dy + dmu_dy * normal);


    float par_t_intersect_par_y = -glm::dot(surface_normal_world, (dpin_dy+ i.t * dd_dy))
                                  /(glm::dot(surface_normal_world, glm::normalize(d_out)));

    glm::vec4 dp_intersect_dy = dpin_dy + i.t * dd_dy + par_t_intersect_par_y * glm::normalize(d_out);



    ////////////

    ////////////
    //Surface Differentials
    glm::vec4 hitpoint_world = p_out + i.t * d_out;
    glm::vec4 hitpoint_object =  i.shape->getInvCTM() * hitpoint_world;

    glm::vec4 du_dp = glm::vec4(i.shape->getTextureCoordinateDerivativeU(hitpoint_object, i.normal_object), 0.f);
    float du_dx  = glm::dot(du_dp, i.shape->getInvCTM() * dp_intersect_dx);


    glm::vec4 dv_dp = glm::vec4(i.shape->getTextureCoordinateDerivativeV(hitpoint_object, i.normal_object), 0.f);
    float dv_dx  = glm::dot(dv_dp, i.shape->getInvCTM() * dp_intersect_dx);

    float du_dy  = glm::dot(du_dp, i.shape->getInvCTM() * dp_intersect_dy);
    float dv_dy  = glm::dot(dv_dp, i.shape->getInvCTM() * dp_intersect_dy);


    glm::vec4 dp_dx_object =  i.shape->getInvCTM() * dp_intersect_dx;
    glm::vec4 dp_dy_object =  i.shape->getInvCTM() * dp_intersect_dy;

    auto dn_dx_object = glm::vec4(i.shape->getSurfaceNormalDerivativeX(hitpoint_object, i.normal_object, dp_dx_object), 0.f);

    auto dn_dy_object = glm::vec4(i.shape->getSurfaceNormalDerivativeY(hitpoint_object, i.normal_object, dp_dy_object), 0.f);



    //n_world = convertNormalToWorld(n_object)

    //dn_world/dx = d_convertNormalObjectToWorld(n_object)/dx
    //convertNormalObjectToWorld = n'/|n'|
    //n ' = sign(det(CTM) *  (CTM^-1)^(t) * n_o
    /*Therefore d_convertNormalObj.../dx =
     *
     * (dn'_dx * (n' dot n') - n' * n' dot dn'_dx) / (n' dot n') ^ (3/2)
     * and dn'_dx = sign(det(CTM) *  (CTM^-1)^(t) * dn_o/dx


    (par_d_par_y * glm::dot(d_world, d_world) - d_world * glm::dot(d_world, par_d_par_y))
                                / glm::pow(glm::dot(d_world,d_world), 3.f/2.f); ;
*/
    auto M = glm::sign(glm::determinant(i.shape->getCTM()))
             * glm::transpose(glm::mat3(i.shape->getInvCTM()));


    glm::vec4 n_world_unnormalized = glm::vec4( M * glm::vec3(i.normal_object) , 0.f);
    glm::vec4 dn_world_unnormalized_dx =  glm::vec4(M * glm::vec3(dn_dx_object) , 0.f);
    glm::vec4 dn_world_unnormalized_dy =  glm::vec4(M * glm::vec3(dn_dy_object) , 0.f);

    auto dn_dx = (dn_world_unnormalized_dx * glm::dot(n_world_unnormalized, n_world_unnormalized) -
                  n_world_unnormalized * glm::dot(n_world_unnormalized, dn_world_unnormalized_dx) )
                 / glm::pow(glm::dot(n_world_unnormalized, n_world_unnormalized),3.f/2.f);

    auto dn_dy = (dn_world_unnormalized_dy * glm::dot(n_world_unnormalized, n_world_unnormalized) -
                  n_world_unnormalized * glm::dot(n_world_unnormalized, dn_world_unnormalized_dy) )
                 / glm::pow(glm::dot(n_world_unnormalized, n_world_unnormalized),3.f/2.f);

    RayDifferentials rds = RayDifferentials{dp_intersect_dx, dd_dx, dp_intersect_dy, dd_dy};
    SurfaceDifferentials sds = SurfaceDifferentials{du_dx, dv_dx, du_dy, dv_dy, dn_dx, dn_dy};



    const auto& textureMap = i.shape->getPrimitive().material.textureMap;
    std::optional<glm::vec2> footprint = std::nullopt;
    if(textureMap.isUsed){
        const auto& original = scene.getRenderData().textures.find(textureMap.filename)->second;
        auto w = original.width;
        auto h = original.height;
        float par_s_par_u = textureMap.repeatU * w;
        float par_s_par_x = par_s_par_u * du_dx;
        float par_t_par_v = -textureMap.repeatV * h;
        float par_t_par_x = par_t_par_v *  dv_dx;
        glm::vec2 parstparx = glm::vec2(par_s_par_x*dx, par_t_par_x*dx);

        float par_s_par_y = par_s_par_u * du_dy;
        float par_t_par_y = par_t_par_v * dv_dy;

        glm::vec2 parstpary = glm::vec2(par_s_par_y*dy, par_t_par_y*dy);
        float X = glm::length(parstparx);
        float Y = glm::length(parstpary);
        footprint = glm::vec2(X,Y);
    }


    i.differentials = Differentials{rds,sds,footprint};


}

