#include "sceneparser.h"
#include "scenefilereader.h"
#include <glm/gtx/transform.hpp>

#include <chrono>
#include <iostream>

bool SceneParser::parse(std::string filepath, RenderData &renderData)
{
    ScenefileReader fileReader = ScenefileReader(filepath);
    bool success = fileReader.readJSON();
    if (!success)
    {
        return false;
    }

    // Populate renderData with global data, lights, and camera data
    renderData.globalData = fileReader.getGlobalData();
    renderData.cameraData = fileReader.getCameraData();

    // Populate renderData's list of primitives and their transforms.
    // This will involve traversing the scene graph, and we recommend
    // you create a helper function to do so!

    /*
     *
     * dfs(node, ctm):
     * (0) if node is nullptr: return;
     * (1) ctm gets updated with every transform in node.transformations // order handled and enforced by list arrange
     * (2) for every primitive:,
     *     a) construct it RenderShapeData(primitive, CTM)
     * (3) for every light:
     *      a) construct it With dir and pos  ?? What did handout say about applying transforms to light??
     *      b) explanation gotten from office hours: light is also in its local coord just like objects so
     *      we gotta trasnsform
     *  (4) For every child
     *      (call dfs(child, parent_ctm, render data)
     */

    renderData.shapes.clear();
    renderData.lights.clear();
    renderData.volumes.clear();

    glm::mat4 cumulative_trasnform_matrix = glm::mat4{1.f};
    dfs(fileReader.getRootNode(), cumulative_trasnform_matrix, renderData);

    return true;
}

void SceneParser::dfs(SceneNode *node, glm::mat4 cumulative_transform_matrix, RenderData &renderData)
{
    if (!node)
    {
        return;
    }

    // 1. Update the cumulative_transform_matrix
    for (auto &transform : node->transformations)
    {
        cumulative_transform_matrix *= getTransformMatrix(transform);
    }

    // 2. For Every Primitive
    // Construct It

    for (auto &primitive : node->primitives)
    {
        renderData.shapes.push_back(RenderShapeData{*primitive, cumulative_transform_matrix});
    }

    // 2b. For every volume: like primitives, it takes the ctm of its group
    for (auto &volume : node->volumes)
    {
        renderData.volumes.push_back(RenderVolumeData{*volume, cumulative_transform_matrix});
    }

    // 3. For Every Light
    // Construct It
    for (auto &light : node->lights)
    {
        // pos and dir of light
        // dir = light->dir * ctm
        // pos = @origin from office hours
        // For each light you encounter, construct a SceneLightData and append it to
        // renderData.lights. Light positions should be transformed as points, and directions
        // should be transformed as vectors, both into world space.

        // points w = 1.
        // vector w = 0.
        auto transformed_pos = cumulative_transform_matrix * glm::vec4{0.f, 0.f, 0.f, 1.f};
        auto transformed_dir = cumulative_transform_matrix * glm::vec4{light->dir[0], light->dir[1], light->dir[2], 0.f};

        auto transformed_uvec = cumulative_transform_matrix * light->uvec;
        auto transformed_vvec = cumulative_transform_matrix * light->vvec;
        renderData.lights.push_back(
            SceneLightData{
                light->id,
                light->type,
                light->color,
                light->function,
                transformed_pos,
                transformed_dir,
                light->penumbra,
                light->angle,
                light->width,
                light->height,
                transformed_uvec,
                transformed_vvec,
                light->usteps,
                light->vsteps});
    }

    // 4. Call DFS for all children...
    for (auto &child : node->children)
    {
        dfs(child, cumulative_transform_matrix, renderData);
    }
}

glm::mat4 SceneParser::getTransformMatrix(const SceneTransformation *transform)
{
    switch (transform->type)
    {
    case TransformationType::TRANSFORMATION_TRANSLATE:
        return glm::translate(transform->translate);
    case TransformationType::TRANSFORMATION_SCALE:
        return glm::scale(transform->scale);
    case TransformationType::TRANSFORMATION_ROTATE:
        return glm::rotate(transform->angle, transform->rotate);
    case TransformationType::TRANSFORMATION_MATRIX:
        return transform->matrix;
    default:
        return glm::mat4(1.f);
    }
}