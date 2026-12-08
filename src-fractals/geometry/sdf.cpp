#include "sdf.h"
#include <iostream>



//adapted from https://iquilezles.org/articles/distfunctions/
float SphereSDF::sdf(glm::vec3 v) const{
    return glm::length(v) - .5f;
}

//follows capped cone, but using 0 = r2 and .5  = r1, h= 1
float ConeSDF::sdf(glm::vec3 v) const{
    glm::vec2 q(glm::length(glm::vec2(v.x,v.z)), v.y);
    glm::vec2 k1(0.f, .5f);
    glm::vec2 k2(-.5f, 1.f);
    glm::vec2 ca(q.x - glm::min(q.x, (q.y<0.f)?.5f:0.f), glm::abs(q.y)-.5f);
    glm::vec2 cb = q - k1 + k2 * glm::clamp(glm::dot(k1-q,k2)/glm::dot(k2,k2), 0.f,1.f);
    float s = (cb.x < 0.f && ca.y < 0.f) ? -1.f : 1.f;
    return s * glm::sqrt(glm::min(glm::dot(ca,ca),glm::dot(cb,cb)));
}

float CubeSDF::sdf(glm::vec3 v) const{
    return sdBox(v, glm::vec3(0.5f));
}

//h=1, r=.5
float CylinderSDF::sdf(glm::vec3 v) const{
    glm::vec2 d = glm::abs(glm::vec2(length(v.xz()),v.y)) -glm::vec2(.5f,.5f);
    return glm::min(glm::max(d.x,d.y),0.f) + glm::length(glm::max(d,0.f));
}

glm::vec4 SphereSDF::normalAt(glm::vec3 p) const{
    return glm::vec4(p, 0.f);
}

glm::vec4 CubeSDF::normalAt(glm::vec3 p) const{
    glm::vec4 normal(0.f);
    glm::vec3 a = glm::abs(p);
    if(a.x > a.y && a.x > a.z){
        if(p.x > 0.f)
            normal.x = 1.0f;
        else
            normal.x = -1.0f;
    }
    else if(a.y > a.x && a.y > a.z){
        if(p.y > 0.f)
            normal.y = 1.0f;
        else
            normal.y = -1.0f;
    }
    else{
        if(p.z > 0.f)
            normal.z = 1.0f;
        else
            normal.z = -1.0f;
    }
    return normal;
}

glm::vec4 CylinderSDF::normalAt(glm::vec3 p) const{
    glm::vec4 normal(0.f);
    if(glm::abs(p.y) - .5f > glm::length(glm::vec2(p.x,p.z)) - .5f){
        if(p.y > 0.f){
            normal.y = 1.f;
        }
        else{
            normal.y = -1.f;
        }
    }
    else{
        normal.x = p.x;
        normal.z = p.z;
    }
    return normal;
}

glm::vec4 ConeSDF::normalAt(glm::vec3 p) const{
    glm::vec4 normal(0.f);
    if(glm::abs(p.y+.5f) < glm::abs(glm::length(glm::vec2(p.x,p.z)) - (.5-p.y)/2.f))
        normal.y = -1.f;
    else{
        normal.x = p.x;
        normal.y = (.5f - p.y)/4;
        normal.z = p.z;
    }
    return normal;
}

//https://iquilezles.org/articles/normalsSDF/
glm::vec4 SDF::normalAt(glm::vec3 p) const {
    float epsilon = 0.00001f;
    glm::vec2 h(epsilon, 0.f);
    return glm::vec4(glm::normalize(glm::vec3(
                         sdf(p+h.xyy()) - sdf(p-h.xyy()),
                         sdf(p+h.yxy()) - sdf(p-h.yxy()),
                         sdf(p+h.yyx()) - sdf(p-h.yyx())
                         )),0.f);
}


//https://www.cs.williams.edu/~morgan/cs371-f14/reading/implicit.pdf
std::optional<Intersection> SDF::rayMarch(const RenderShapeData& shape, const glm::vec4& eye_world, const glm::vec4& d_world) const {
    std::vector<std::optional<Intersection>> candidate_t;
    auto position = shape.getInvCTM() * eye_world; //eye_object
    auto direction = shape.getInvCTM() * d_world; //d_object


    //Find t0 and tMax
    float edge_value = .5f + .0001f;

    float t0 = INFINITY;
    float t1 = -INFINITY;
    std::optional<float> t_test;
    for(int axis = 0; axis < 3; axis++){
        for (auto val : {-edge_value, edge_value}){
            t_test = rayInterPlane(position,direction, axis, val);
            if(t_test.has_value()){
                auto intersect = position + t_test.value() * direction;
                int alt_axis_1 = (axis+1) % 3;
                int alt_axis_2 = (axis+2) % 3;
                if (intersect[alt_axis_1] >= -edge_value && intersect[alt_axis_1] <= edge_value && intersect[alt_axis_2] >= -edge_value && intersect[alt_axis_2] <=edge_value) {
                    t0 = std::min(t0,t_test.value());
                    t1 = std::max(t1,t_test.value());
                }
            }
        }
    }

    float epsilon = 0.00001f;
    int MAX_STEPS = ms.maxSteps;
    int steps = 0;

    float d_length = glm::length(direction);
    float t = std::max(0.f, t0);
    float distance = this->sdf(position + direction * t);
    float sign = distance < 0.f? -1.f : 1.f;
    distance *= sign;

    float previous_t;


    bool hit = false;


    if (t0 > t1 || t1 < 0.f) {
        g_totalRays += 1;
        g_misses += 1;
        return std::nullopt;
    }

    //Sphere Tracing!!!
    if(ms.sphereTrace){
        for(int i =0; i < MAX_STEPS && t < t1 && distance > epsilon; i++){
            steps++;
            t += distance/d_length;
            distance =  sign * this->sdf(position + direction * t);
        }
        if(distance < epsilon){
            hit = true;
        }
    }
    //Ray Marching!!!
    else if(ms.rayMarch){
        float dt = (t1-t)/MAX_STEPS;
        for(int i = 0; i < MAX_STEPS; i++){
            steps++;
            previous_t = t;
            t = std::min(t+dt, t1);
            distance =  sign * this->sdf(position + direction * t);
            if(distance <= 0.f){//overshoot
                hit = true;
                float t_mid;
                for(int k = 0; k < 100; k++){
                    t_mid = (t - previous_t) * .5 + previous_t;
                    distance =  sign * this->sdf(position + direction * t_mid);
                    if(distance > 0.f){
                        previous_t = t_mid;
                        if(distance < epsilon)
                            break;
                    }
                    else
                        t = t_mid;
                }
                t = previous_t;
                break;
            }
        }
    }
    else{
        std::cerr << "Settings for ray marching not properly set" << std::endl;
    }
    g_totalSteps += steps;
    g_totalRays += 1;
    if(!hit){
        g_misses += 1;
        return std::nullopt;
    }
    g_hits += 1;
    return Intersection(t,this->normalAt(glm::vec3(position+direction*t)), &shape);
}

