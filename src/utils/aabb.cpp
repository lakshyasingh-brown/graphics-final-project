#include "aabb.h"




AABB::AABB(glm::vec3 AA, glm::vec3 BB) :
    AA(AA),
    BB(BB)
{}

;
AABB::AABB(glm::vec3 AA, glm::vec3 BB, const Intersectable *leaf_shape) :
    AA(AA),
    BB(BB),
    leaf_shape(leaf_shape)
{}

AABB::AABB(glm::vec3 AA, glm::vec3 BB, std::vector<std::unique_ptr<Intersectable>> subAABBs):
    AA(AA),
    BB(BB),
    children(std::move(subAABBs))
{}

void AABB::extendToInclude(const AABB& other){
    this->AA = glm::min(this->AA, other.AA);
    this->BB = glm::max(this->BB, other.BB);
}


const glm::vec3 AABB::getCentroid(){
    return (AA + BB) * .5f;
}

void AABB::addChild(std::unique_ptr<AABB> other){
    extendToInclude(*other);
    children.push_back(std::move(other));
}

std::optional<Intersection> AABB::getFastIntersection(const glm::vec4& position, const glm::vec4& direction) const{

    // Is position in AABB?. If yes, return intersection
    if (position.x >= AA.x && position.x <= BB.x &&
        position.y >= AA.y && position.y <= BB.y &&
        position.z >= AA.z && position.z <= BB.z) {
        return Intersection{0.0f, Face::CUBE_X};
    }
    //otherwise

    const Face faces[3] = {Face::CUBE_X, Face::CUBE_Y, Face::CUBE_Z};
    std::optional<Intersection> best_intersection = std::nullopt;
    for (int i  = 0; i <= 2; i++){ //iterates through each face of the AABB
        if(direction[i] == 0){//is it parallel?
            if (position[i] < AA[i] || position[i] > BB[i]) return std::nullopt; //if it is outside the boundaries, exit
        }
        int j = (i+1) %3; //y axis when i = 0
        int k = (j+1) %3; //z axis when i = 0. each moves forward as i increases
        float candidate_t = (AA[i] - position[i])/direction[i]; //t value at intersection on axis i
        if (candidate_t >0 ){
            auto intersection_vec = position + candidate_t * direction;
            if ( intersection_vec[j] > AA[j] && intersection_vec[j] < BB[j] //check if intersection with i plane is within bounds for j plane
                && intersection_vec[k] > AA[k] && intersection_vec[k] < BB[k] ){ //check if intersection with  plane is within bounds for k plane
                if(!best_intersection || candidate_t < best_intersection.value().t)
                    best_intersection = {candidate_t, faces[i]};
            }
        }
        //repeats this for the planes of the max coordinate
        candidate_t = (BB[i] - position[i])/direction[i]; //t value at intersection on axis i
        if (candidate_t >0 ){
            auto intersection_vec = position + candidate_t * direction;
            if ( intersection_vec[j] > AA[j] && intersection_vec[j] < BB[j]
                && intersection_vec[k] > AA[k] && intersection_vec[k] < BB[k] ){
                if(!best_intersection || candidate_t < best_intersection.value().t)
                    best_intersection = {candidate_t, faces[i]};
            }
        }
    }
    return best_intersection;

}



std::optional<Intersection> AABB::getIntersection(const glm::vec4& position, const glm::vec4& direction) const{
    auto t_box = getFastIntersection(position,direction);
    if(t_box){
        if (this->leaf_shape){
            return this->leaf_shape.value()->getIntersection(position, direction);
        }
        else{
            std::optional<Intersection> best_intersection;
            for(const auto& box : this->children){
                auto candidate_intersection = box->getIntersection(position,direction);
                if(candidate_intersection){
                    if(!best_intersection || candidate_intersection.value().t < best_intersection->t){
                        best_intersection = candidate_intersection;
                    }
                }
            }
            return best_intersection;

        }
    } else {
        return std::nullopt;
    }
}
std::unique_ptr<AABB> buildBVHRecursion (std::vector<std::unique_ptr<AABB>> BBs){
    if(BBs.size() == 1){
        return std::move(BBs[0]);
    }
    else {
        glm::vec3 mins = glm::vec3(INFINITY);
        glm::vec3 maxs = glm::vec3(-INFINITY);
        for(const auto& BB : BBs){
            auto c = BB->getCentroid();
            mins = glm::min(c,mins);
            maxs = glm::max(c,maxs);
        }
        glm::vec3 difs = maxs-mins;
        int axis = difs.x > difs.y ? ((difs.x > difs.z) ? 0 : 2) : ((difs.y>difs.z) ? 1 : 2);
        auto greater_than_along_axis = [axis] (const std::unique_ptr<AABB>& left, const std::unique_ptr<AABB>& right){
            return left->getCentroid()[axis] > right->getCentroid()[axis];
        };

        std::sort(BBs.begin(), BBs.end(), greater_than_along_axis);
        std::vector<std::unique_ptr<AABB>> leftHalf;
        std::vector<std::unique_ptr<AABB>> rightHalf;

        auto mid_point = BBs.size()/2;
        for (int i = 0; i < mid_point; i++) {
            leftHalf.push_back(std::move(BBs[i]));
        }
        for (int i = mid_point; i < BBs.size(); i++) {
            rightHalf.push_back(std::move(BBs[i]));
        }

        auto leftHalfAABB = buildBVHRecursion(std::move(leftHalf));
        auto rightHalfAABB = buildBVHRecursion(std::move(rightHalf));


        auto both = std::make_unique<AABB>(glm::vec3(INFINITY), glm::vec3(-INFINITY));
        both->addChild(std::move(leftHalfAABB));
        both->addChild(std::move(rightHalfAABB));
        return std::move(both);
    }
}


std::unique_ptr<AABB> buildBVH(const std::vector<std::unique_ptr<RenderShapeData> > &shapes){

    std::vector<std::unique_ptr<AABB>> object_BBs;
    for(const auto& shape : shapes){
        object_BBs.push_back(std::make_unique<AABB>(shape->getAABB()));
    }


    return std::move(buildBVHRecursion(std::move(object_BBs)));

}

