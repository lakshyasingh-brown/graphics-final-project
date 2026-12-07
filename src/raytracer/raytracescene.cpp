#include "raytracescene.h"
#include "geometry/aabb.h"

RayTraceScene::RayTraceScene(int width, int height, const RenderData &metaData):
    m_camera(Camera(m_height, m_width, metaData.cameraData)),
    m_renderData(metaData),
    m_height(height),
    m_width(width) {
    // Optional TODO: implement this. Store whatever you feel is necessary.


}


const RenderData& RayTraceScene::getRenderData() const {
    return this->m_renderData;
};

const int& RayTraceScene::width() const {
    return this->m_width;
}

const int& RayTraceScene::height() const {
    return this->m_height;
}

const SceneGlobalData& RayTraceScene::getGlobalData() const {
    return this->m_renderData.globalData;
}

const Camera& RayTraceScene::getCamera() const {
    return this->m_camera;
}


const std::optional<std::unique_ptr<AABB>>& RayTraceScene::getAABB() const{
    return this->rootAABB;
}


void RayTraceScene::createAABB(){
    this->rootAABB = buildBVH(this->getRenderData().shapes);
}
