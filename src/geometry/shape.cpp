#include "shape.h"
#include "aabb.h"
#include "glm/ext/scalar_constants.hpp"
#include <iostream>

RenderShapeData::RenderShapeData(ScenePrimitive prim, glm::mat4 ctm){
    this->ctm = ctm;
    this->inv_ctm = glm::inverse(ctm);
    this->primitive = prim;
}


AABB RenderShapeData::getAABB() const{
    glm::vec3 min_corner( INFINITY);//start in opposite corner
    glm::vec3 max_corner(-INFINITY);//start in opposite corner

    for (float x : {-0.5f, 0.5f})
        for (float y : {-0.5f, 0.5f})
            for (float z : {-0.5f, 0.5f}) {
                glm::vec3 test_corner = glm::vec3(this->getCTM() * glm::vec4(x, y, z, 1.0f));
                min_corner = glm::min(min_corner, test_corner);
                max_corner = glm::max(max_corner, test_corner);
            }

    return AABB(min_corner, max_corner, this);
}



float getUofSide(float x, float z){
    auto theta = std::atan2(z,x);
    if(theta < 0)
        return -theta/(2 * glm::pi<float>());
    else
        return 1 - (theta/(2 *glm::pi<float>()));
}

std::optional<Intersection> Sphere::getIntersection(const glm::vec4& eye_world, const glm::vec4& d_world) const {
    std::vector<std::optional<Intersection>> candidate_t;
    auto position = this->getInvCTM() * eye_world; //eye_object
    auto direction = this->getInvCTM() * d_world; //d_object

    float a = glm::dot(direction.xyz() ,direction.xyz());
    float b = 2.f * glm::dot(position.xyz(),direction.xyz());
    float c = glm::dot(position.xyz(),position.xyz()) - .25f;
    float discriminant = b*b - 4*a*c;
    if (discriminant > 0){
        auto t1 = (-b + std::sqrt(discriminant ))/ (2 * a);
        auto t2 = (-b - std::sqrt(discriminant ))/ (2 * a);
        candidate_t.push_back( Intersection{t1});
        candidate_t.push_back( Intersection{t2});
    }
    Intersection min_i = Intersection{INFINITY};
    for (auto i : candidate_t){
        if(i->t > 0.0f && i->t<min_i.t){
            min_i = i.value();
        }
    }
    if(min_i.t == INFINITY){
        return std::nullopt;
    }
    min_i.shape = this;
    min_i.normal_object = glm::normalize(glm::vec4(glm::vec3(position + min_i.t * direction), 0.f));
    return min_i;
}

glm::vec2 Sphere::getUV(const glm::vec4& p_world, const glm::vec4& n_object) const {
    float u;
    float v;
    glm::vec4 o_position =  this->getInvCTM() * p_world;
    u = .5f - std::fabs(o_position.y) < glm::epsilon<float>() ? .5f : getUofSide(o_position.x, o_position.z);
    v =  glm::asin(o_position.y/.5f)/glm::pi<float>()+ 1.f/2.f;
    return glm::vec2 (u,v);
}


glm::vec3 Sphere::getTextureCoordinateDerivativeU(const ::glm::vec4& o_position, const glm::vec4& normal_object) const{
    //consider passing object_space so that we don't have to compute it twice for each partial derivative
    return glm::vec3 {1.f/(2.f * glm::pi<float>()) * (o_position.z/(o_position.x * o_position.x + o_position.z * o_position.z)),
                     0.f,
                     -1.f/(2.f * glm::pi<float>()) * (o_position.x/(o_position.x * o_position.x + o_position.z * o_position.z))};
}
glm::vec3 Sphere::getTextureCoordinateDerivativeV(const ::glm::vec4& o_position, const glm::vec4& normal_object) const{
    return glm::vec3 {0.f,
                     1.f/(glm::pi<float>() * glm::sqrt(.25 - o_position.y*o_position.y)),
                     0.f};
}


std::optional<Intersection> Cone::getIntersection(const glm::vec4& eye_world, const glm::vec4& d_world) const {

    std::vector<std::optional<Intersection>> candidate_t;
    auto position = this->getInvCTM() * eye_world; //eye_object
    auto direction = this->getInvCTM() * d_world; //d_object

    auto a = (direction.x * direction.x + direction.z * direction.z - 1.f/4.f * direction.y * direction.y);
    auto b = 2 * position.x * direction.x + 2 * position.z * direction.z - 1/2.f *position.y*direction.y + 1.f/4.f*direction.y;
    auto c = position.x*position.x +position.z * position.z - 1.f/4 * position.y * position.y + 1.f/4 * position.y - 1.f/16.f;
    auto discriminant = (b * b - (4 * a * c));
    if(discriminant > 0){
        std::optional<float> t_side = (-b + std::sqrt(discriminant ))/ (2 * a);

        auto v_temp = position + t_side.value() * direction;
        if(t_side.has_value()){
            if (v_temp.y <= 0.5f && v_temp.y >= -0.5f){

                candidate_t.push_back(Intersection{t_side.value(), glm::vec4(v_temp.x, (.5f - v_temp.y)/4.f, v_temp.z, 0.f)});
            }
        }

        t_side = (-b - std::sqrt(discriminant) )/ (2 * a);

        if(t_side.has_value()){
            v_temp = position + t_side.value() * direction;//vector solutions
            if (v_temp.y <= 0.5f && v_temp.y >= -0.5f){
                candidate_t.push_back(Intersection{t_side.value(), glm::vec4(v_temp.x, (.5f - v_temp.y)/4.f, v_temp.z, 0.f)});
            }
        }
    }

    auto t_face= rayInterPlane(position,direction,1,-0.5) ; // Check for an intersection with the bottom cap;
    if(t_face.has_value()){
        auto t_face_vec = position + t_face.value() *  direction;//TODO, check types. d is a float vector, but maybe should be double??
        if(t_face_vec.x * t_face_vec.x + t_face_vec.z * t_face_vec.z <= .25f){
            candidate_t.push_back(Intersection{t_face.value(),  glm::vec4(0.f, -1.f, 0.f, 0.f)});
        }
    }
    Intersection min_i = Intersection{INFINITY};
    for (auto i : candidate_t){
        if(i->t > 0.0f && i->t<min_i.t){
            min_i = i.value();
        }
    }
    if(min_i.t == INFINITY){
        return std::nullopt;
    }
    min_i.shape = this;

    return min_i;
}

glm::vec2 Cone::getUV(const glm::vec4& p_world, const glm::vec4& n_object) const {
    float u;
    float v;
    glm::vec4 o_position =  this->getInvCTM() * p_world;
    if(n_object.y == -1.f){
        u = o_position.x + .5f;
        v = o_position.z + .5;
    }
    else {
        v = o_position.y+.5f;
        u = .5f - o_position.y < glm::epsilon<float>() ? .5f : getUofSide(o_position.x, o_position.z);
    }
    return glm::vec2 (u,v);
}



glm::vec3 Cone::getTextureCoordinateDerivativeU(const ::glm::vec4& o_position, const glm::vec4& normal_object) const{
    //consider passing object_space so that we don't have to compute it twice for each partial derivative
    if(normal_object.y == -1.f) //on the bottom
        return glm::vec3{1.f,0.f,0.f};
    return glm::vec3 {1.f/(2.f * glm::pi<float>()) * (o_position.z/(o_position.x * o_position.x + o_position.z * o_position.z)),
                     0.f,
                     -1.f/(2.f * glm::pi<float>()) * (o_position.x/(o_position.x * o_position.x + o_position.z * o_position.z))};
}
glm::vec3 Cone::getTextureCoordinateDerivativeV(const ::glm::vec4& o_position, const glm::vec4& normal_object) const{
    if(normal_object.y == -1.f) //on the bottom
        return glm::vec3{0.f,0.f,1.f};
    return glm::vec3 {0.f, 1.f, 0.f};
}

std::optional<Intersection> Cylinder::getIntersection(const glm::vec4& eye_world, const glm::vec4& d_world) const {
    std::vector<std::optional<Intersection>> candidate_t;
    auto position = this->getInvCTM() * eye_world; //eye_object
    auto direction = this->getInvCTM() * d_world; //d_object
    auto a = (direction.x * direction.x + direction.z * direction.z);
    auto b = 2 * (position.x * direction.x + position.z * direction.z);
    auto c = position.x*position.x +position.z * position.z - 0.25f;
    auto discriminant = (b * b - (4 * a * c));
    if(discriminant > 0){
        std::optional<float> t_side = (-b + std::sqrt(discriminant ))/ (2 * a);

        glm::vec4 v_temp;
        if(t_side.has_value()){
            v_temp = position + t_side.value() * direction;
            if (v_temp.y <= 0.5f && v_temp.y >= -0.5f){
                candidate_t.push_back(Intersection{t_side.value(), glm::vec4(v_temp.x, 0.f, v_temp.z, 0.f)});
            }
        }

        t_side = (-b - std::sqrt(discriminant) )/ (2 * a);

        if(t_side.has_value()){
            v_temp = position + t_side.value() * direction;//vector solutions
            if (v_temp.y <= 0.5f && v_temp.y >= -0.5f){
                candidate_t.push_back(Intersection{t_side.value(), glm::vec4(v_temp.x, 0.f, v_temp.z, 0.f)});
            }
        }
    }

    auto t_face = rayInterPlane(position,direction,1,0.5) ; // Check for an intersection with the top cap;
    if(t_face.has_value()){
        auto t_face_vec = position + t_face.value() *  direction;//TODO, check types. d is a float vector, but maybe should be double??
        if(t_face_vec.x * t_face_vec.x + t_face_vec.z * t_face_vec.z <= .25f){
            candidate_t.push_back(Intersection{t_face.value(),  glm::vec4(0.f, 1.f, 0.f, 0.f)});
        }
    }
    t_face= rayInterPlane(position,direction,1,-0.5) ; // Check for an intersection with the top cap;
    if(t_face.has_value()){
        auto t_face_vec = position + t_face.value() *  direction;//TODO, check types. d is a float vector, but maybe should be double??
        if(t_face_vec.x * t_face_vec.x + t_face_vec.z * t_face_vec.z <= .25f){
            candidate_t.push_back(Intersection{t_face.value(),  glm::vec4(0.f, -1.f, 0.f, 0.f)});
        }
    }
    Intersection min_i = Intersection{INFINITY};
    for (auto i : candidate_t){
        if(i->t > 0.0f && i->t<min_i.t){
            min_i = i.value();
        }
    }
    if(min_i.t == INFINITY){
        return std::nullopt;
    }
    min_i.shape = this;

    return min_i;
}


glm::vec2 Cylinder::getUV(const glm::vec4& p_world, const glm::vec4& n_object) const {
    float u;
    float v;
    glm::vec4 o_position =  this->getInvCTM() * p_world;
    if(n_object.y == -1.f || n_object.y == 1.f){
        u = o_position.x + .5f;
        v = -n_object.y * o_position.z + .5;
    }
    else {
        u = getUofSide(o_position.x, o_position.z);
        v = o_position.y + .5f;
    }
    return glm::vec2 (u,v);
}


glm::vec3 Cylinder::getTextureCoordinateDerivativeU(const ::glm::vec4& o_position, const glm::vec4& normal_object) const{
    //consider passing object_space so that we don't have to compute it twice for each partial derivative
    if(normal_object.y == -1.f || normal_object.y == 1.f){
        return glm::vec3(1.0f, 0.f, 0.f);
    }
    return glm::vec3 {1.f/(2.f * glm::pi<float>()) * (o_position.z/(o_position.x * o_position.x + o_position.z * o_position.z)),
                     0.f,
                     -1.f/(2.f * glm::pi<float>()) * (o_position.x/(o_position.x * o_position.x + o_position.z * o_position.z))};
}
glm::vec3 Cylinder::getTextureCoordinateDerivativeV(const ::glm::vec4& o_position, const glm::vec4& normal_object) const{
    if(normal_object.y == -1.f || normal_object.y == 1.f){
        return glm::vec3( 0.f,
                         0.f,
                         -normal_object.y );
    }
    return glm::vec3 {0.f, 1.f, 0.f};
}


std::optional<Intersection> Cube::getIntersection(const glm::vec4& eye_world, const glm::vec4& d_world) const {
    std::vector<std::optional<Intersection>> candidate_t;
    auto position = this->getInvCTM() * eye_world; //eye_object
    auto direction = this->getInvCTM() * d_world; //d_object

    std::optional<float> t;

    for(int axis = 0; axis < 3; axis++){
        for (auto val : {-.5f, .5f}){
            t = rayInterPlane(position,direction, axis, val);
            if(t.has_value()){
                auto intersect = position + t.value() * direction;
                int alt_axis_1 = (axis+1) % 3;
                int alt_axis_2 = (axis+2) % 3;
                if (intersect[alt_axis_1] >= -.5f && intersect[alt_axis_1] <= .5f && intersect[alt_axis_2] >= -.5f && intersect[alt_axis_2] <=.5f) {
                    glm::vec4 norm (0.f);
                    if(intersect[axis] > 0)
                        norm[axis] = 1.f;
                    else
                        norm[axis] = -1.f;
                    candidate_t.push_back(Intersection{t.value(), norm});
                }
            }
        }
    }
    Intersection min_i = Intersection{INFINITY};
    for (auto i : candidate_t){
        if(i->t > 0.0f && i->t<min_i.t){
            min_i = i.value();
        }
    }
    if(min_i.t == INFINITY){
        return std::nullopt;
    }
    min_i.shape = this;

    return min_i;
}


glm::vec2 Cube::getUV(const glm::vec4& p_world, const glm::vec4& n_object) const {
    float u;
    float v;
    glm::vec4 o_position =  this->getInvCTM() * p_world;
    if(n_object.x == -1.f || n_object.x == 1.f){
        v = o_position.y + .5f;
        u = o_position.x > 0 ?  -o_position.z + .5f : o_position.z + .5f;
    }
    else if(n_object.y == -1.f || n_object.y == 1.f) {
        u = o_position.x + .5f;
        v = o_position.y > 0 ?  -o_position.z + .5f : o_position.z + .5f;
    }
    else if(n_object.z == -1.f || n_object.z == 1.f){
        v = o_position.y + .5f;
        u = o_position.z > 0 ?  o_position.x + .5f : -o_position.x + .5f;

    }
    else{
        std::cerr << "FLOATING POINT ERROR!!!!" << std::endl;
    }

    return glm::vec2 (u,v);
}


glm::vec3 Cube::getTextureCoordinateDerivativeU(const ::glm::vec4& o_position, const glm::vec4& normal_object) const{
    //consider passing object_space so that we don't have to compute it twice for each partial derivative
    if(normal_object.x == -1.f || normal_object.x == 1.f){
        if(o_position.x>0)
            return glm::vec3(0.f, 0.f, -1.f);
        else
            return glm::vec3(0.f, 0.f, 1.f);
    }
    else if(normal_object.y == -1.f || normal_object.y == 1.f) {
        return glm::vec3(1.f, 0.f, 0.f);
    }
    else if(normal_object.z == -1.f || normal_object.z == 1.f) {
        if(o_position.z>0)
            return glm::vec3(1.f, 0.f, 0.f);
        else
            return glm::vec3(-1.f, 0.f, 0.f);
    }
    std::cerr << "floating point error!!" <<std::endl;
    return glm::vec3 (0.f);

}

glm::vec3 Cube::getTextureCoordinateDerivativeV(const ::glm::vec4& o_position, const glm::vec4& normal_object) const{
    if(normal_object.x == -1.f || normal_object.x == 1.f){
        return glm::vec3(0.f, 1.f, 0.f);
    }
    else if(normal_object.y == -1.f || normal_object.y == 1.f) {
        if(o_position.y>0)
            return glm::vec3(0.f, 0.f, -1.f);
        else
            return glm::vec3(0.f, 0.f, 1.f);
    }
    else if(normal_object.z == -1.f || normal_object.z == 1.f) {
        return glm::vec3(0.f, 1.f, 0.f);
    }
    std::cerr << "floating point error!!" <<std::endl;
    return glm::vec3 (0.f);
}


const ScenePrimitive& RenderShapeData::getPrimitive() const{
    return this->primitive;
}
const glm::mat4& RenderShapeData::getCTM() const{
    return this->ctm;

}
const glm::mat4& RenderShapeData::getInvCTM() const{
    return this->inv_ctm;

}
