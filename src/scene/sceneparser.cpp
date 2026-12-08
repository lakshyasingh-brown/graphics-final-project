#include "sceneparser.h"
#include "scenefilereader.h"
#include <glm/gtx/transform.hpp>

#include <chrono>
#include <iostream>

void SceneParser::DFT(SceneNode* node, glm::mat4 ctm, RenderData& renderData)
{
    if (node == nullptr)
        return;

    for (SceneTransformation* t : node->transformations)
    {
        switch (t->type)
        {
        case TransformationType::TRANSFORMATION_TRANSLATE:
            ctm = ctm * glm::translate(t->translate);
            break;
        case TransformationType::TRANSFORMATION_ROTATE:
            ctm = ctm * glm::rotate(t->angle, t->rotate);
            break;
        case TransformationType::TRANSFORMATION_SCALE:
            ctm = ctm * glm::scale(t->scale);
            break;
        case TransformationType::TRANSFORMATION_MATRIX:
            ctm = ctm * t->matrix;
            break;
        }
    }

    for (ScenePrimitive* prim : node->primitives)
    {
        RenderShapeData shape;
        shape.primitive = *prim;
        shape.ctm = ctm;

        renderData.shapes.push_back(shape);
    }

    for (auto &volume : node->volumes)
    {
        renderData.volumes.push_back(RenderVolumeData{*volume, ctm});
    }


    for (SceneLight* light : node->lights)
    {
        SceneLightData data;
        data.id = light->id;
        data.type = light->type;
        data.color = light->color;
        data.function = light->function;
        data.penumbra = light->penumbra;
        data.angle = light->angle;
        data.width = light->width;
        data.height = light->height;
        data.pos = ctm * glm::vec4(0.f, 0.f, 0.f, 1.f);
        data.dir = ctm * light->dir;
        // Area lights: edges are directions (w = 0), so the CTM scales/rotates but doesn't move them
        data.uvec = ctm * light->uvec;
        data.vvec = ctm * light->vvec;
        data.usteps = light->usteps;
        data.vsteps = light->vsteps;
        renderData.lights.push_back(data);
    }

    for (SceneNode* child : node->children)
    {
        DFT(child, ctm, renderData);
    }
}

bool SceneParser::parse(std::string filepath, RenderData &renderData) {
    ScenefileReader fileReader = ScenefileReader(filepath);
    bool success = fileReader.readJSON();
    if (!success) {
        return false;
    }

    renderData.cameraData = fileReader.getCameraData();
    renderData.globalData = fileReader.getGlobalData();

    SceneNode* root = fileReader.getRootNode();
    renderData.shapes.clear();
    renderData.lights.clear();
    renderData.volumes.clear();

    DFT(root, glm::mat4(1.0f), renderData);

    return true;
}
