#pragma once

#include "raytracer/raytracer.h"
#include "scenedata.h"
#include"geometry/shape.h"
#include "utils/imagereader.h"
#include <vector>
#include <string>
#include <unordered_map>

// Struct which contains all the data needed to render a scene
struct RenderData {
    SceneGlobalData globalData;
    SceneCameraData cameraData;

    std::vector<SceneLightData> lights;
    std::vector<std::unique_ptr<RenderShapeData>> shapes;
    std::unordered_map<std::string, Image> textures;
    std::unordered_map<std::string, std::vector<Image>> mipMapChains;
};

class SceneParser {
public:
    // Parse the scene and store the results in renderData.
    // @param filepath    The path of the scene file to load.
    // @param renderData  On return, this will contain the metadata of the loaded scene.
    // @return            A boolean value indicating whether the parse was successful.
    static bool parse(std::string filepath, RenderData &renderData, MarchSettings& ms);
    static bool populateTextures(RenderData& renderData, bool enableMipMapping);
};
