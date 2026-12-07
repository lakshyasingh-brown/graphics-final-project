#include "mesh.h"
#include "aabb.h"
#include <fstream>
#include <iostream>
#include <sstream>



Triangle::Triangle(    glm::vec3& v1,
                   glm::vec3& v2,
                   glm::vec3& v3,
                   glm::vec3& n1,
                   glm::vec3& n2,
                   glm::vec3& n3) :
    v1(v1),
    v2(v2),
    v3(v3),
    n1(n1),
    n2(n2),
    n3(n3)
{  }

//https://en.wikipedia.org/wiki/Möller–Trumbore_intersection_algorithm
//https://www.scratchapixel.com/lessons/3d-basic-rendering/ray-tracing-rendering-a-triangle//barycentric-coordinates.html
std::optional<Intersection> Triangle::getIntersection(const glm::vec4& position, const glm::vec4& direction) const {
    glm::vec3 p (position.x, position.y, position.z);
    glm::vec3 d (direction.x, direction.y, direction.z);
    glm::vec3 n = glm::cross(v2 - v1, v3 -v1) ;
    if(std::abs(glm::dot(n, direction.xyz())) <std::numeric_limits<float>::epsilon())//parallel
        return std::nullopt;
    float t = (glm::dot(n, v1 - position.xyz()))/(glm::dot(n, direction.xyz()));
    if(t>0){
        glm::vec3 i = p + t * d;
        float area = glm::dot(n, n);
        float u = glm::dot(n, glm::cross(v2 - i, v3 - i)) / area;
        float v = glm::dot(n, glm::cross(v3 - i, v1 - i)) / area;
        float w = glm::dot(n, glm::cross(v1 - i, v2 - i)) / area;
        if(u >= 0 && v >= 0 && w >= 0)
            return Intersection(t, glm::vec4(n,0.f), {}, this);//might need to bring back to world space here. This is in object space
    }
    return std::nullopt;
}


AABB Triangle::getAABB() const {
    glm::vec3 min_corner = glm::min(v1, glm::min(v2, v3));
    glm::vec3 max_corner = glm::max(v1, glm::max(v2, v3));
    return AABB(min_corner, max_corner, this);
}

Mesh::Mesh(ScenePrimitive prim, glm::mat4 ctm) :
    RenderShapeData(prim, ctm)
{
    this->loadMesh();

    std::vector<std::unique_ptr<AABB>> object_BBs;
    for(const auto& triangle : this->triangles){
        object_BBs.push_back(std::make_unique<AABB>(triangle.getAABB()));
    }

    this->rootAABB = buildBVHRecursion(std::move(object_BBs));
}

void Mesh::loadMesh(){
    std::ifstream file(this->getPrimitive().meshfile);
    if (!file.is_open()) {
        std::cerr << "Could not open file" <<std::endl;
    }
    std::string line;
    while(std::getline(file, line)){
        std::istringstream stream(line);
        std::vector<std::string> tokens(
            (std::istream_iterator<std::string>(stream)),
            std::istream_iterator<std::string>()
            );
        if(tokens.empty()) continue;
        if (tokens[0] == "v"){
            vertices.push_back(glm::vec3(std::stof(tokens[1]), std::stof(tokens[2]), std::stof(tokens[3])));
        }
        if (tokens[0] == "vn"){
            normals.push_back(glm::vec3(std::stof(tokens[1]), std::stof(tokens[2]), std::stof(tokens[3])));
        }
        if (tokens[0] == "f"){ // this only works if the faces are v_index//n_index or just v_index
            triangles.push_back(Triangle(vertices[std::stoi(tokens[1]) - 1], vertices[std::stoi(tokens[2]) - 1], vertices[std::stoi(tokens[3]) -1],
                                         normals[std::stoi(tokens[1].substr(tokens[1].rfind('/') + 1)) - 1],
                                         normals[std::stoi(tokens[2].substr(tokens[2].rfind('/') + 1)) - 1],
                                         normals[std::stoi(tokens[3].substr(tokens[3].rfind('/') + 1)) - 1])
                                );
        } //will need to fix this for next assignment if meshes that are not either f v_index or f v_index//n_index
    }
}



std::optional<Intersection> Mesh::getIntersection(const glm::vec4& eye_world, const glm::vec4& d_world) const {
    auto position = this->getInvCTM() * eye_world; //eye_object
    auto direction = this->getInvCTM() * d_world; //d_object

    std::optional<Intersection> i = this->rootAABB->getIntersection(position, direction);

    if(i) i->shape = this;
    return i;

}

glm::vec2 Mesh::getUV(const glm::vec4& position_world, const glm::vec4& normal_object) const {
    std::cerr << "TEXTURES ON MESHES NOT IMPLEMENTED YET" << std::endl;
    return glm::vec2(0.f,0.f);
}



glm::vec3 Mesh::getTextureCoordinateDerivativeU(const ::glm::vec4& position_world, const glm::vec4& normal_object) const {
    std::cerr << "TEXTURES ON MESHES NOT IMPLEMENTED YET" << std::endl;
    return glm::vec3(0.f);

}
glm::vec3 Mesh::getTextureCoordinateDerivativeV(const ::glm::vec4& position_world, const glm::vec4& normal_object) const {
    std::cerr << "TEXTURES ON MESHES NOT IMPLEMENTED YET" << std::endl;
    return glm::vec3(0.f);
}



glm::vec3 Mesh::getSurfaceNormalDerivativeX(const glm::vec4& position_world, const glm::vec4& d_world, const glm::vec4& dp_dx) const{
    return glm::vec3(0.f);
}
glm::vec3 Mesh::getSurfaceNormalDerivativeY(const glm::vec4& position_world, const glm::vec4& d_world, const glm::vec4& dp_dy) const{
    return glm::vec3(0.f);
}



AABB Mesh::getAABB() const {
    glm::vec3 min_corner( INFINITY);//start in opposite corner
    glm::vec3 max_corner(-INFINITY);//start in opposite corner
    for(const auto& vertex : vertices){

        glm::vec3 v_world = glm::vec3(this->getCTM() * glm::vec4(vertex.x, vertex.y, vertex.z, 1.0f));
        min_corner = glm::min(min_corner, v_world);
        max_corner = glm::max(max_corner, v_world);
    }

    return AABB(min_corner, max_corner, this);
};
