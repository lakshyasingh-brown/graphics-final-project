#include "bvh.h"
#include <algorithm>
#include <numeric>




void AABB::update_AABB_for(const glm::vec3& point) {

    // Has to be component wise
    // so we update each component as needed...
    vertex_min = glm::min(vertex_min, point);
    vertex_max = glm::max(vertex_max, point);
}


void AABB::update_AABB_for(const AABB& box) {
    // Update for the box's min and max ...
    update_AABB_for(box.vertex_min);
    update_AABB_for(box.vertex_max);
}

glm::vec3 AABB::get_centroid() const {
    return (vertex_min + vertex_max) /2.0f;
}


std::optional<float> AABB::get_t_for_ray(const Ray& ray) const {
// North star: Ray = P + td
// so t = Ray - P / dir
// With Ray in this case being our bound ...
// we gotta do this for each axis (x,y,z)
// and within  each axis we do this for each bound (axis_min, axis_max)

// so let's calculate t0s and t1s for x, y, z.
// 6 ts to choose from
auto get_t_for_axis = [](float bound, float origin, float direction) -> float {
    // t = (bound - origin) / direction
    // safe to divide by direction cause I checked in the caller
    // for potential of dir == 0(parallel case)
    return (bound - origin)/direction;
};

// TODO(oSamDavis): Talk about the importance of this
// Like how the ray direction can influence what we look at as t_min and t_max.
// only does swap if need be
auto potentially_swap_ts = [](float& t_min, float& t_max) {
    if(t_min > t_max) {
        float temp = t_min;
        t_min = t_max;
        t_max = temp;
    }
};


float inf  = std::numeric_limits<float>::infinity();
float neg_inf = -std::numeric_limits<float>::infinity();


float enter = neg_inf;
float exit = inf;


for(int i = 0; i < 3; ++i) {
    // Parallel line case, check if the ray is within bounds
    if(ray.dir[i] == 0) {
        // continue searching other axis if the position is within the
        // bounds of this axis, could be a hit somewhere else
        if (ray.pos[i] >= vertex_min[i] && ray.pos[i]<=vertex_max[i]){
            continue;
        }
        else {
            // if the position is not even within the bounds of the axis
            // quickly return no t.
            return std::nullopt;
        }
    }

    float t_min = get_t_for_axis(vertex_min[i], ray.pos[i] ,ray.dir[i]);
    float t_max = get_t_for_axis(vertex_max[i], ray.pos[i] ,ray.dir[i]);
    potentially_swap_ts(t_min, t_max);

    enter = std::max(enter, t_min);
    exit = std::min(exit, t_max);
}

// check and make sure the hit is within this box so return it
// TODO: add comments to why this is the condition
if(enter <= exit && exit >= 0) {
    return enter;
}

return std::nullopt;
}


BVH::BVH() {}


void BVH::construct(const std::vector<AABB>& objects_world_bounding_boxes) {
    // recursive helper for node construction
    // object_indices <= which objects are in this node.

    if(objects_world_bounding_boxes.empty()) {
        return;
    }

    std::vector<int> object_indices(objects_world_bounding_boxes.size());

    // iota is kinda cool
    std::iota(object_indices.begin(), object_indices.end(), 0);
    root = construct_node(objects_world_bounding_boxes, object_indices, 0);
}


std::unique_ptr<BVHNode> BVH::construct_node(const std::vector<AABB>& objects_world_bounding_boxes,
                                        std::vector<int> object_indices,
                                             int depth) {
    auto node = std::make_unique<BVHNode>();


    // A node's bounding box is the combo of all bounding boxes
    // in this node.
    for(const auto& index: object_indices) {
        node->bounding_box.update_AABB_for(objects_world_bounding_boxes[index]);
    }

    // leaf condition ...
    if(object_indices.size() == 1) {
        node->primitives_indices = object_indices;
        return node;
    }

    int axis = depth % 3;

    // sort indices based of centroids of alternating axis...
    std::sort(object_indices.begin(), object_indices.end(), [&objects_world_bounding_boxes, &axis](int a, int b){
        return objects_world_bounding_boxes[a].get_centroid()[axis] < objects_world_bounding_boxes[b].get_centroid()[axis];
    });

    auto mid = object_indices.begin() + object_indices.size()/2;
    std::vector<int> left_half(object_indices.begin(), mid);
    std::vector<int> right_half(mid, object_indices.end());

    node->left = construct_node(objects_world_bounding_boxes, left_half, depth+1);
    node->right = construct_node(objects_world_bounding_boxes, right_half, depth+1);

    return node;
}
