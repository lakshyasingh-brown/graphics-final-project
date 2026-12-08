#include "sdf.h"

//https://iquilezles.org/articles/mandelbulb/
//https://www.shadertoy.com/view/ltfSWn
float Mandelbulb::sdf(glm::vec3 p) const{
    return findSample(p).distance;
}

glm::vec3 Mandelbulb::getColorAt(glm::vec3 p_world) const {
    auto orbit_trap = findSample(glm::vec3(this->getInvCTM()*glm::vec4(p_world,1.f))).orbit_trap;
    glm::vec3 color(0.15f);
    color = glm::mix(color, glm::vec3(0.10f,0.20f,0.30f), glm::clamp(orbit_trap.y,0.f,1.f) );
    color = glm::mix( color, glm::vec3(0.02f,0.10f,0.30f), glm::clamp(orbit_trap.z*orbit_trap.z,0.f,1.f) );
    color = glm::mix( color, glm::vec3(0.30f,0.10f,0.02f), glm::clamp(glm::pow(orbit_trap.w,6.0f),0.f,1.f) );
    return color;
}

OrbitSample Mandelbulb::findSample(glm::vec3 p) const{
    float toFractalSpace = 2.5f;
    float toObjectSpace = 1/toFractalSpace;
    glm::vec3 p_object = p* toFractalSpace;
    glm::vec3 w = p_object;
    float m = glm::dot(w,w);
    float dz = 1.0;
    glm::vec4 trap (glm::abs(w), m);
    for (int i = 0; i < 5 && m < 256.f; i++){
        dz = 8.0f * glm::pow(m, 3.5f) * dz + 1.0f;

        float r = glm::length(w);
        float b = 8.0f * glm::acos(w.y/r);
        float a = 8.0f * glm::atan(w.x, w.z);
        w = p_object + float(glm::pow(r,8.0)) * glm::vec3(glm::sin(b)*glm::sin(a),
                                                           glm::cos(b),
                                                           glm::sin(b)*glm::cos(a));
        trap = glm::min(trap, glm::vec4(glm::abs(w), m));

        m = glm::dot(w,w);

    }
    float distance = (.25f * glm::log(m) * glm::sqrt(m)/ dz) * toObjectSpace;
    if (m < 4.f) distance = -glm::abs(distance);
    return OrbitSample{ distance, trap};
}

glm::vec2 Mandelbulb::getUV(const glm::vec4&, const glm::vec4&) const {
    return glm::vec2(0.f);
}
glm::vec3 Mandelbulb::getTextureCoordinateDerivativeU(const glm::vec4&, const glm::vec4&) const {
    return glm::vec3(0.f);
}
glm::vec3 Mandelbulb::getTextureCoordinateDerivativeV(const glm::vec4&, const glm::vec4&) const {
    return glm::vec3(0.f);
}
glm::vec3 Mandelbulb::getSurfaceNormalDerivativeX(const glm::vec4&, const glm::vec4&, const glm::vec4&) const {
    return glm::vec3(0.f);
}
glm::vec3 Mandelbulb::getSurfaceNormalDerivativeY(const glm::vec4&, const glm::vec4&, const glm::vec4&) const {
    return glm::vec3(0.f);
}


float MengerSponge::sdf(glm::vec3 v) const{
    glm::vec3 p = v*2.f;

    float distance = sdBox(p,glm::vec3(1.f));
    float s = 1.f;
    for(int m = 0; m<4; m++){
        glm::vec3 a = glm::mod(p*s, 2.f) - 1.f;
        s*=3.f;
        glm::vec3 r = glm::abs(1.f - 3.f*glm::abs(a));
        float da = std::max(r.x,r.y);
        float db = std::max(r.y,r.z);
        float dc = std::max(r.z,r.x);
        float c = (std::min(da,std::min(db,dc))-1.0)/s;
        if(c>distance)
            distance = c;
    }
    return distance/2.f;

}

glm::vec2 MengerSponge::getUV(const glm::vec4&, const glm::vec4&) const {
    return glm::vec2(0.f);
}
glm::vec3 MengerSponge::getTextureCoordinateDerivativeU(const glm::vec4&, const glm::vec4&) const {
    return glm::vec3(0.f);
}
glm::vec3 MengerSponge::getTextureCoordinateDerivativeV(const glm::vec4&, const glm::vec4&) const {
    return glm::vec3(0.f);
}
glm::vec3 MengerSponge::getSurfaceNormalDerivativeX(const glm::vec4&, const glm::vec4&, const glm::vec4&) const {
    return glm::vec3(0.f);
}
glm::vec3 MengerSponge::getSurfaceNormalDerivativeY(const glm::vec4&, const glm::vec4&, const glm::vec4&) const {
    return glm::vec3(0.f);
}