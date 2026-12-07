#include "sceneparser.h"
#include "geometry/sdf.h"
#include "scenefilereader.h"
#include <glm/gtx/transform.hpp>
#include "geometry/mesh.h"
#include "geometry/shape.h"
#include "filters/mipmap.h"

#include <chrono>
#include <iostream>





void populateRenderData(SceneNode& node, RenderData& renderData, glm::mat4 ctm, bool sphereTrace, bool efficient){

    for (auto t : node.transformations){
        switch(t->type){
        case(TransformationType::TRANSFORMATION_TRANSLATE):
            ctm *= glm::translate(t->translate);
            break;
        case TransformationType::TRANSFORMATION_SCALE:
            ctm *= glm::scale(t->scale);
            break;
        case TransformationType::TRANSFORMATION_ROTATE:
            ctm *= glm::rotate(t->angle, t->rotate);
            break;
        case TransformationType::TRANSFORMATION_MATRIX:
            ctm *= t->matrix;
            break;
        }
    }

    for(auto light : node.lights){
        auto light_data = SceneLightData {
            light->id,
            light->type,
            light->color,
            light->function,
            ctm * glm::vec4(0.0f, 0.0f, 0.0f, 1.0f),//takes origin point in object(light) space to world space
            ctm * light->dir,
            light->penumbra,
            light->angle,
            light->width,
            light->height
        };
        renderData.lights.push_back(light_data);
    }
    for(auto prim : node.primitives){
        switch(prim->type){
        case PrimitiveType::PRIMITIVE_CUBE:
            if(sphereTrace){
                auto sdf = std::make_unique<CubeSDF>(CubeSDF(*prim, ctm));
                sdf.get()->setEfficient(efficient);
                renderData.shapes.push_back(std::move(sdf));
            }
            else renderData.shapes.push_back(std::make_unique<Cube>(Cube(*prim, ctm)));
            break;
        case PrimitiveType::PRIMITIVE_CONE:
            if(sphereTrace){
                auto sdf = std::make_unique<ConeSDF>(ConeSDF(*prim, ctm));
                sdf.get()->setEfficient(efficient);
                renderData.shapes.push_back(std::move(sdf));
            }
            else renderData.shapes.push_back(std::make_unique<Cone>(Cone(*prim, ctm)));
            break;
        case PrimitiveType::PRIMITIVE_CYLINDER:
            if(sphereTrace){
                auto sdf = std::make_unique<CylinderSDF>(CylinderSDF(*prim, ctm));
                sdf.get()->setEfficient(efficient);
                renderData.shapes.push_back(std::move(sdf));
            }
            else renderData.shapes.push_back(std::make_unique<Cylinder>(Cylinder(*prim, ctm)));
            break;
        case PrimitiveType::PRIMITIVE_SPHERE:
            if(sphereTrace){
                auto sdf = std::make_unique<SphereSDF>(SphereSDF(*prim, ctm));
                sdf.get()->setEfficient(efficient);
                renderData.shapes.push_back(std::move(sdf));
            }
            else renderData.shapes.push_back(std::make_unique<Sphere>(Sphere(*prim, ctm)));
            break;
        case PrimitiveType::PRIMITIVE_MESH:
            renderData.shapes.push_back(std::make_unique<Mesh>(Mesh(*prim, ctm)));
            break;
        case PrimitiveType::PRIMITIVE_MANDELBULB:
            if(sphereTrace){
                auto sdf = std::make_unique<Mandelbulb>(Mandelbulb(*prim, ctm));
                sdf.get()->setEfficient(efficient);
                renderData.shapes.push_back(std::move(sdf));
            }
            else {
                std::cerr << "Can't render Mandelbulb without Sphere Tracing on" << std::endl;
            }
            break;
        case PrimitiveType::PRIMITIVE_MENGERSPONGE:
            if(sphereTrace){
                auto sdf = std::make_unique<MengerSponge>(MengerSponge(*prim, ctm));
                sdf.get()->setEfficient(efficient);
                renderData.shapes.push_back(std::move(sdf));
            }
            else {
                std::cerr << "Can't render MengerSponge without Sphere Tracing on" << std::endl;
            }
            break;

            break;

        }
    }

    for(SceneNode* child : node.children){
        populateRenderData(*child, renderData, ctm, sphereTrace, efficient);
    }
}

bool SceneParser::parse(std::string filepath, RenderData& renderData, bool sphereTrace, bool efficient) {
    ScenefileReader fileReader = ScenefileReader(filepath);
    bool success = fileReader.readJSON();
    if (!success) {
        return false;
    }


    renderData.globalData = fileReader.getGlobalData();
    renderData.cameraData = fileReader.getCameraData();

    populateRenderData(*fileReader.getRootNode(), renderData, glm::mat4(1.0f), sphereTrace, efficient);

    return true;
}



bool SceneParser::populateTextures(RenderData& renderData, bool enableMipMapping) {
    for(const auto& shape : renderData.shapes){
        const auto& textureMap = shape->getPrimitive().material.textureMap;
        if(textureMap.isUsed)
            if(!renderData.textures.contains(textureMap.filename)){
                std::optional<Image> image = loadImageFromFile(textureMap.filename);
                if(!image)
                    return false;
                renderData.textures[textureMap.filename] = image.value();
                if (enableMipMapping)
                    renderData.mipMapChains[textureMap.filename] = generateMipmapChain(image.value());
            }
    }
    return true;
}
