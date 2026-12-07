#ifndef AABB_H
#define AABB_H
#include <glm/glm.hpp>
#include "shape.h"



class AABB : public Intersectable{
public:

    AABB(glm::vec3 AA, glm::vec3 BB);
    AABB(glm::vec3 AA, glm::vec3 BB, const Intersectable* leaf_shape) ;
    AABB(glm::vec3 AA, glm::vec3 BB, std::vector<std::unique_ptr<Intersectable>> subAABBs) ;


    std::optional<Intersection> getFastIntersection(const glm::vec4& position, const glm::vec4& direction) const;
    std::optional<Intersection> getIntersection(const glm::vec4& position, const glm::vec4& direction)const override;
    void extendToInclude(const AABB& other);
    void addChild(std::unique_ptr<AABB> other);
    const glm::vec3 getCentroid();
    const float getExtent();



private:
    std::vector<std::unique_ptr<Intersectable>> children;//needed to make these unique_ptrs so they can keep the AABBs without needing them to be saved somewhere else
    std::optional<const Intersectable*> leaf_shape; // maybe get rid of this. Need to keep it a pointer and not unique because the AABB does not own this shape.

    glm::vec3 AA;
    glm::vec3 BB;
};

std::unique_ptr<AABB> buildBVH(const std::vector<std::unique_ptr<RenderShapeData>>& shapes);

std::unique_ptr<AABB> buildBVHRecursion (std::vector<std::unique_ptr<AABB>> BBs);






#endif // AABB_H