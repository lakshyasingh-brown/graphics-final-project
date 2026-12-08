#ifndef BVH_H
#define BVH_H

#include <glm/glm.hpp>
#include <limits>
#include <optional>
#include "utils/ray.h"
#include <vector>
#include <memory>

// Axis-Aligned Bounding Box
struct AABB {

public:
    // Updates the AABB vertices if point neccessitates that
    // If point makes us grow the bounds, we will...
    void update_AABB_for(const glm::vec3& point);

    void update_AABB_for(const AABB& box);

    glm::vec3 get_centroid() const;

    // Let these start from respecrive infinities ...
    // min  == inf
    // max == -inf
    glm::vec3 vertex_min{std::numeric_limits<float>::infinity()};
    glm::vec3 vertex_max{-std::numeric_limits<float>::infinity()};

    // Uses slab tests to see if a Ray intersects
    // with this AABB
    std::optional<float> get_t_for_ray(const Ray& ray) const;


};


struct BVHNode{
    // bounding box for this node
    AABB bounding_box;

    std::unique_ptr<BVHNode> left;
    std::unique_ptr<BVHNode> right;

    std::vector<int> primitives_indices;

    bool is_leaf() const{
        return left == nullptr && right == nullptr;
    }
};

class BVH
{
public:
    BVH();

    std::unique_ptr<BVHNode> root;

    // construction phase
    void construct(const std::vector<AABB>& objects_world_bounding_boxes);

    // construction phase
    std::unique_ptr<BVHNode> construct_node(const std::vector<AABB>& objects_world_bounding_boxes,
                                            std::vector<int> object_indices,
                                            int depth);
};

#endif // BVH_H
