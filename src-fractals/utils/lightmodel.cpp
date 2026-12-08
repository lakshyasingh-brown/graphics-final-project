#include "lightmodel.h"
#include "glm/ext/scalar_constants.hpp"
#include "raytracer/raytracer.h"
#include "raytracer/raytracescene.h"
#include "rgba.h"
#include <glm/glm.hpp>
#include "geometry/shape.h"
#include "filters/raydifferentials.h"
#include "utils/mippalette.h"
#include "geometry/sdf.h"


RGBA toRGBA(const glm::vec4 &illumination) {
    // Task 1
    auto convert = [](auto val) {
        return static_cast<std::uint8_t>( 255 * std::clamp(val, 0.0f, 1.0f)) ;
    };

    return RGBA{convert(illumination.r), convert(illumination.g), convert(illumination.b)};
}


float falloff(auto x, auto theta_inner, auto theta_outer){
    auto var = (x-theta_inner)/(theta_outer-theta_inner);
    return -2 * glm::pow(var, 3) + 3* glm::pow(var,2);
}

glm::vec4 interpolate(const glm::vec4 v1, const glm::vec4 v2, const float alpha)  {
    return alpha * v2 + (1-alpha) * v1;
}



RGBA interpolateRGBA(const RGBA r1, const RGBA r2, const float alpha)  {
    glm::vec4 v1 (r1.r, r1.g, r1.b, r1.a);
    glm::vec4 v2 (r2.r, r2.g, r2.b, r2.a);
    auto interpolant =  alpha * v2 + (1-alpha) * v1;
    return RGBA{std::uint8_t(interpolant.r), std::uint8_t(interpolant.g), std::uint8_t(interpolant.b), std::uint8_t(interpolant.a)};
}


RGBA interpolateQColor(const QColor r1, const QColor r2, const float alpha)  {
    glm::vec4 v1 (r1.red(), r1.green(), r1.blue(), r1.alpha());
    glm::vec4 v2 (r2.red(), r2.green(), r2.blue(), r2.alpha());
    auto interpolant =  alpha * v2 + (1-alpha) * v1;
    return RGBA{std::uint8_t(interpolant.r), std::uint8_t(interpolant.g), std::uint8_t(interpolant.b), std::uint8_t(interpolant.a)};
}


glm::vec4 getTextureValue(const glm::vec4 p_world, const Intersection i,
                          const std::unordered_map<std::string, Image>& textures,
                          TextureFilterType filter_type
                          )  {
    glm ::vec2 uv =i.shape->getUV(p_world, i.normal_object);
    float u = uv.x;
    float v = uv.y;
    const auto& textureMap = i.shape->getPrimitive().material.textureMap;
    const auto& img = textures.find(textureMap.filename);
    auto w = img->second.width;
    auto h = img->second.height;
    const auto& data = img->second.data;
    float s = u * textureMap.repeatU * w;
    float t = (1-v) * textureMap.repeatV * h;
    int c1 = ((int)std::floor(u * textureMap.repeatU * w) % w + w) % w;
    int r1 = ((int)std::floor((1-v) * textureMap.repeatV * h) % h + h) % h;
    RGBA texel;
    if(filter_type == TextureFilterType::Bilinear){
        int c2 = (c1+1) % w;
        int r2 = (r1+1) % h;
        auto top = interpolateRGBA(data[r1*w + c1], data[r1*w + c2], s-std::floor(s));
        auto bottom = interpolateRGBA(data[r2*w + c1], data[r2*w + c2], s-std::floor(s));
        texel = interpolateRGBA(top,bottom, t-std::floor(t));
    }
    else
        texel = data[r1 * w + c1];

    return glm::vec4(texel.r, texel.g, texel.b, texel.a) / 255.f;
}


glm::vec4 getMipMapTextureValue(const glm::vec4 p_world,
                                const glm::vec4 d_world,
                                const Intersection i,
                                const RayTracer& rayTracer,
                                const RayTraceScene& scene)  {
    const auto filter_type = rayTracer.getConfig().textureFilterType;
    const auto& textureMap = i.shape->getPrimitive().material.textureMap;
    const auto& mipMapChain = scene.getRenderData().mipMapChains.find(textureMap.filename);
    const auto& original = scene.getRenderData().textures.find(textureMap.filename);
    glm::vec2 XY;
    if(i.differentials->footprints)
        XY = i.differentials->footprints.value();
    else{
        std::cerr << "Texture Footprints failed to be set" << std::endl;
        return glm::vec4(0.f);
    }


    RGBA texel;
    if(rayTracer.getConfig().textureFilterType == TextureFilterType::Trilinear){
        float S_log = glm::clamp(std::log2(std::max(XY[0],XY[1])), 0.f, float(mipMapChain->second.size()-1));
        float alpha = S_log - std::floor(S_log);
        int L1 = glm::clamp(int(std::floor(S_log)), 0, int(mipMapChain->second.size()-1));
        int L2 = glm::clamp(int(std::ceil(S_log)), 0, int(mipMapChain->second.size()-1));

        const auto& l1 = mipMapChain->second[L1];
        const auto& l2 = mipMapChain->second[L2];
        glm ::vec2 uv =i.shape->getUV(p_world, i.normal_object);

        float u = uv.x;
        float v = uv.y;
        auto wl1 = l1.width;
        auto hl1 = l1.height;
        const auto& datal1 = l1.data;
        auto wl2 = l2.width;
        auto hl2 = l2.height;
        const auto& datal2 = l2.data;
        float sl1 = u * textureMap.repeatU * wl1;
        float tl1 = (1-v) * textureMap.repeatV * hl1;
        int cl1 = (int)std::floor(u * textureMap.repeatU * wl1) % wl1;
        int rl1 = (int)std::floor((1-v) * textureMap.repeatV * hl1) % hl1;
        float sl2 = u * textureMap.repeatU * wl2;
        float tl2 = (1-v) * textureMap.repeatV * hl2;
        int cl2 = (int)std::floor(u * textureMap.repeatU * wl2) % wl2;
        int rl2 = (int)std::floor((1-v) * textureMap.repeatV * hl2) % hl2;
        RGBA texel1;
        RGBA texel2;
        int c2l1 = (cl1+1) % wl1;
        int r2l1 = (rl1+1) % hl1;
        auto top = interpolateRGBA(datal1[rl1*wl1 + cl1], datal1[rl1*wl1 + c2l1], sl1-std::floor(sl1));
        auto bottom = interpolateRGBA(datal1[r2l1*wl1 + cl1], datal1[r2l1*wl1 + c2l1], sl1-std::floor(sl1));
        texel1 = interpolateRGBA(top,bottom, tl1-std::floor(tl1));


        int c2l2 = (cl2+1) % wl2;
        int r2l2 = (rl2+1) % hl2;
        top = interpolateRGBA(datal2[rl2*wl2 + cl2], datal2[rl2*wl2 + c2l2], sl2-std::floor(sl2));
        bottom = interpolateRGBA(datal2[r2l2*wl2 + cl2], datal2[r2l2*wl2 + c2l2], sl2-std::floor(sl2));
        texel2 = interpolateRGBA(top,bottom, tl2-std::floor(tl2));


        texel = interpolateRGBA(texel1, texel2, alpha);
        if(rayTracer.getConfig().enableMipDebugColors){
            texel = interpolateQColor(mipPalette[L1], mipPalette[L2], alpha);
        }
    }
    else{
        int L = int(glm::clamp(std::ceil(std::log2(std::max(XY[0],XY[1]))), 0.f, float(mipMapChain->second.size()-1)));
        const auto& img = mipMapChain->second[L];
        glm ::vec2 uv =i.shape->getUV(p_world, i.normal_object);
        float u = uv.x;
        float v = uv.y;
        int w = img.width;
        int h = img.height;
        const auto& data = img.data;
        float tx = u * textureMap.repeatU * w;
        float ty = (1-v) * textureMap.repeatV * h;
        int c1 = (int)std::floor(u * textureMap.repeatU * w) % w;
        int r1 = (int)std::floor((1-v) * textureMap.repeatV * h) % h;
        if(filter_type == TextureFilterType::Bilinear){
            int c2 = (c1+1) % w;
            int r2 = (r1+1) % h;
            auto top = interpolateRGBA(data[r1*w + c1], data[r1*w + c2], tx-std::floor(tx));
            auto bottom = interpolateRGBA(data[r2*w + c1], data[r2*w + c2], tx-std::floor(tx));
            texel = interpolateRGBA(top,bottom, ty-std::floor(ty));
        }
        else
            texel = data[r1 * w + c1];



        if (rayTracer.getConfig().enableMipDebugColors){
            texel.r = mipPalette[L].red();
            texel.g = mipPalette[L].green();
            texel.b = mipPalette[L].blue();
        }


    }

    return glm::vec4(texel.r, texel.g, texel.b, texel.a) / 255.f;
}


glm::vec4 phong(const glm::vec4 position, const glm::vec4 d_world,
                glm::vec4 normal,
                const Intersection& i,
                const RayTraceScene &scene,
                const RayTracer &rayTracer){

    auto directionToCamera = -glm::normalize(d_world);
    glm::vec4 illumination(0, 0, 0, 1);
    const auto& globalData = scene.getGlobalData();
    const auto& material = i.shape->getPrimitive().material;

    std::optional<glm::vec3> procedural_color;
    if (i.shape->getPrimitive().type == PrimitiveType::PRIMITIVE_MANDELBULB) {
        const auto* bulb = static_cast<const Mandelbulb*>(i.shape);
        procedural_color = bulb->getColorAt(glm::vec3(position));
    }


    //add the ambient light
    illumination += procedural_color.has_value()? globalData.ka*material.cAmbient * glm::vec4(procedural_color.value(),0.f) : globalData.ka*material.cAmbient;

    for (const SceneLightData &light : scene.getRenderData().lights) {
        glm::vec4 IL;

        float f_att;
        float dist;
        if(light.type == LightType::LIGHT_DIRECTIONAL){
            IL = - light.dir;
            f_att = 1.f;
            dist = INFINITY;
        }
        else{
            IL = light.pos - position;
            dist = glm::length(IL);
            float atten = 1.f/glm::dot(glm::vec3(1.0f, dist, dist * dist), light.function);
            f_att = glm::min(1.0f, atten);
        }

        if(glm::dot(normal, d_world ) > 0)
            normal = -normal;

        auto L = glm::normalize(IL); //normalized vector pointing towards light from position

        if(glm::dot(normal, L) > 0){//if this surface is not pointing away or parallel to the light source, compute the contribution from the light source

            //if this point has an object between it and the light, do not illuminate it from this light source
            if(rayTracer.getConfig().enableShadow){
                std::optional<Intersection> intersection =
                    rayTracer.traceRay(position + 10000.f * glm::epsilon<float>() * L, L, scene);
                //next to lines are "if light is visible
                if(intersection &&  intersection->t < dist){ //if not in shadow
                    continue;
                }
            }//moved into here because the rayTracing is more expensive than just checking if the light even interacts with this point

            auto diffuse_factor = globalData.kd *  (glm::dot(normal, L));
            auto R = -L + (2.f * glm::dot(normal, L) * normal);

            //reflects L across surface and normal. Adds twice the projection on the normal to reflect across surface again.
            auto spec_factor = globalData.ks * glm::pow(glm::max(glm::dot(R ,directionToCamera), 0.f), material.shininess);
            auto illumination_factor = 1.0f;
            if(light.type == LightType::LIGHT_SPOT){
                auto x = glm::acos(glm::dot(glm::normalize(light.dir), -L));
                auto theta_inner = light.angle - light.penumbra;
                if(x <= theta_inner){
                    illumination_factor = 1;
                }
                else if (x < light.angle){
                    illumination_factor = 1 - falloff(x, theta_inner, light.angle);
                }
                else{ //out of spotlight
                    continue;
                }
            }

            auto diffuse_color = material.cDiffuse * diffuse_factor;
            if(material.textureMap.isUsed && rayTracer.getConfig().enableTextureMap){
                glm::vec4 texture_color;
                if(rayTracer.getConfig().enableMipMapping){
                    texture_color =  getMipMapTextureValue(position, d_world, i, rayTracer, scene) * (glm::dot(normal, L));

                }
                else{
                    texture_color = getTextureValue(position, i, scene.getRenderData().textures, rayTracer.getConfig().textureFilterType) * (glm::dot(normal, L));
                }
                diffuse_color = interpolate(diffuse_color, texture_color, material.blend);
            }
            if(procedural_color)
                diffuse_color *= glm::vec4(procedural_color.value(), 0.f);

            illumination += f_att * light.color * illumination_factor * (diffuse_color + material.cSpecular * spec_factor);
        }
    }
    return illumination;


}
glm::vec4 lightFromReflection(const glm::vec4 position, const glm::vec4 d_world,
                              const glm::vec4 normal,
                              const Intersection& i,
                              const RayTraceScene &scene,
                              const RayTracer &rayTracer,
                              const int depth){
    auto directionToCamera = -glm::normalize(d_world);

    auto material = i.shape->getPrimitive().material;
    glm::vec4 illumination(0, 0, 0, 1);
    if(material.cReflective != glm::vec4(0)){
        glm::vec4 reflectedRay = - directionToCamera + 2.f*glm::dot(normal,directionToCamera)*normal;

        auto position_p = position + 10000.f * glm::epsilon<float>() * glm::normalize(reflectedRay);
        auto closest_i = rayTracer.traceRay(position_p,
                                            reflectedRay,
                                            scene);
        if(closest_i){
            if(rayTracer.getConfig().enableMipMapping)
                setReflectedRayFootprint(closest_i.value(), position_p, reflectedRay, i, normal, position, glm::normalize(d_world), rayTracer, scene);
            illumination += scene.getGlobalData().ks * material.cReflective *
                            getColorWithDepth(position,
                                              reflectedRay,
                                              closest_i.value(),
                                              scene,
                                              rayTracer,
                                              depth);
        }
    }
    return illumination;


}
glm::vec4 lightFromRefraction(const glm::vec4 position, const glm::vec4 d_world,
                              glm::vec4 normal,
                              const Intersection& i,
                              const RayTraceScene &scene,
                              const RayTracer &rayTracer,
                              const int depth){

    glm::vec4 illumination(0, 0, 0, 1);
    auto material = i.shape->getPrimitive().material;
    if(material.cTransparent != glm::vec4 (0.f)){
        auto cos_theta_1 = -glm::dot(glm::normalize(d_world), normal);
        bool entering;
        float refraction_coeff;
        if(cos_theta_1 > 0 ){ //are we outside object?
            refraction_coeff = 1.0/material.ior;// outside, then ior of air is 1, and inside the object is the material
            entering = true;
        }
        else{
            entering = false;
            refraction_coeff = material.ior /1.0f;//exiting object
            cos_theta_1 = -cos_theta_1;//value becomes negative because normal needs to flip over surface
            normal = -normal;//normal flips over surface

        }
        //sin_theta_2 = refraction_coeff * sin_theta_1 -> sin_theta_2_sqrd = refraction_coeff_sqrd * sin_theta_1_sqrd =
        auto sin_theta_2_sqrd = refraction_coeff * refraction_coeff * ( 1- cos_theta_1*cos_theta_1);
        if(!(sin_theta_2_sqrd>1)){
            float normal_coeff = refraction_coeff * cos_theta_1 - glm::sqrt(1 - sin_theta_2_sqrd);
            glm::vec4 refractedRay = glm::normalize(d_world) * refraction_coeff + normal * normal_coeff;
            auto position_p = position + 10000.f * glm::epsilon<float>() * glm::normalize(refractedRay);
            auto closest_i = rayTracer.traceRay(position_p , glm::normalize(refractedRay), scene);
            if(closest_i){
                if(rayTracer.getConfig().enableMipMapping)
                    setRefractedRayFootprint(closest_i.value(),
                                             position_p,
                                             refractedRay,
                                             i,
                                             normal,
                                             position,
                                             glm::normalize(d_world),
                                             rayTracer, scene,
                                             refraction_coeff);
                glm::vec4 transparency_factor = entering?
                                                    scene.getGlobalData().kt * material.cTransparent
                                                         : glm::vec4(1.0f);
                illumination += transparency_factor * getColorWithDepth(position_p,
                                                                        refractedRay,
                                                                        closest_i.value(),
                                                                        scene,
                                                                        rayTracer,
                                                                        depth
                                                                        );
            }
        }
    }
    return illumination;
}

glm::vec4 getColorWithDepth(const glm::vec4 eye_world, const glm::vec4 d_world, const Intersection closest_i,
                            const RayTraceScene &scene,
                            const RayTracer &rayTracer,
                            int depth){
    if (depth < rayTracer.getConfig().maxRecursiveDepth || (!rayTracer.getConfig().enableReflection && !rayTracer.getConfig().enableRefraction)){//need to rethink this one
        auto position = eye_world + closest_i.t * glm::normalize(d_world);
        auto material = closest_i.shape->getPrimitive().material;
        auto normal = glm::normalize(convertNormalObjectToWorld(*closest_i.shape, closest_i.normal_object));
        glm::vec4 illumination(0, 0, 0, 1);
        illumination += phong(position,
                              d_world,
                              normal,
                              closest_i,
                              scene,rayTracer);

        if(rayTracer.getConfig().enableReflection)
            illumination += lightFromReflection(position,
                                                d_world,
                                                normal,
                                                closest_i,
                                                scene,rayTracer,
                                                depth+1);



        //https://graphics.stanford.edu/courses/cs148-10-summer/docs/2006--degreve--reflection_refraction.pdf
        if(rayTracer.getConfig().enableRefraction){
            illumination += lightFromRefraction(position,
                                                d_world,
                                                normal,
                                                closest_i,
                                                scene,rayTracer,
                                                depth+1);

        }
        return illumination;
    }
    return glm::vec4(0.f);

}

RGBA getColor(const glm::vec4 eye_world, const glm::vec4 d_world,  Intersection closest_i,
              const RayTraceScene &scene,
              const RayTracer &rayTracer){
    if(rayTracer.getConfig().enableMipMapping)
        setPrimaryRayFootprint(closest_i, eye_world, d_world, rayTracer, scene);


    glm::vec4 illumination = getColorWithDepth(eye_world, d_world, closest_i, scene, rayTracer, 0);
    RGBA returnValue = toRGBA(illumination);
    return returnValue;
}