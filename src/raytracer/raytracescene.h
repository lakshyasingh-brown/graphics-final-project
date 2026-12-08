#pragma once

#include "utils/scenedata.h"
#include "utils/sceneparser.h"
#include "camera/camera.h"
#include "objects/shape.h"
#include "bvh.h"
#include "utils/imagereader.h"

#include <memory> // <- for unique ptr
#include <unordered_map>

#include "objects/volume.h"

// A class representing a scene to be ray-traced

// Feel free to make your own design choices for RayTraceScene, the functions below are all optional / for your convenience.
// You can either implement and use these getters, or make your own design.
// If you decide to make your own design, feel free to delete these as TAs won't rely on them to grade your assignments.

// Similar to RenderData but pulling out what exactly I need to render an object...
struct ObjectRenderData
{

    // bounding box for this object.
    AABB world_bounding_box;

    std::unique_ptr<Shape> shape;
    // obj => world
    glm::mat4 ctm;
    // world => obj for them rays.
    glm::mat4 inverse_ctm;

    // transforms object normals to world normals.
    glm::mat3 normal_to_world_special_matrix;

    // material for the object
    SceneMaterial material;

    // for texture indexing
    const Image *texture_image;

    // for mip mapping and anti aliasing
    // we store varying downsampled levels of the texture
    const std::vector<std::unique_ptr<Image>> *texture_mip_levels;
};

// Not sure I fully get this ... but I'll comeback ...
// But maybe the parsed and constructed scene from the
// SceneParser. So we Parse into a RayTracerScene...
class RayTraceScene
{
public:
    RayTraceScene(int width, int height, bool mipmap_enabled, bool gaussian_prefilter, const RenderData &metaData);

    // The getter of the width of the scene
    const int &width() const;

    // The getter of the height of the scene
    const int &height() const;

    // getter for reconstructed object data
    const std::vector<ObjectRenderData> &getObjectRenderData() const;

    // Volumes parsed from the scene file
    const std::vector<Volume> &getVolumes() const;

    // Getter for lights in the scene ...
    const std::vector<SceneLightData> &getLights() const;

    // The getter of the global data of the scene
    const SceneGlobalData &getGlobalData() const;

    // The getter of the shared pointer to the camera instance of the scene
    const Camera &getCamera() const;

    const BVH &getBVH() const;

private:
    std::unique_ptr<Shape> getShapeForType(PrimitiveType type);

    int width_;
    int height_;
    Camera camera_;
    std::vector<ObjectRenderData> object_render_data_;
    BVH bvh_;

    // Illuminate stuff:
    std::vector<SceneLightData> lights_;
    SceneGlobalData global_data_;

    // With mipmapping, we're not just mapping to one image
    // but a list of images which have been downsampled k number of times.
    std::unordered_map<std::string, std::vector<std::unique_ptr<Image>>> texture_cache;

    // Volumes parsed from the scene file, built once in the constructor
    std::vector<Volume> volumes_;
};
