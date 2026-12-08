#include <stdexcept>
#include "raytracescene.h"
#include "utils/sceneparser.h"
#include "objects/sphere.h"
#include "objects/cylinder.h"
#include "objects/cone.h"
#include "objects/cube.h"
#include "raytrace_utils.h"

#include <QFileInfo>

RayTraceScene::RayTraceScene(int width, int height, bool mipmap_enabled, bool gaussian_prefilter, const RenderData &metaData)
    : width_(width),
      height_(height),
      camera_(metaData.cameraData, width, height),
      lights_(metaData.lights),
      global_data_(metaData.globalData)
{

    std::vector<AABB> scene_objects_bounding_boxes;

    for (const auto &shape : metaData.shapes)
    {
        auto ctm = shape.ctm;
        auto inverse_ctm = glm::inverse(ctm);
        glm::mat3 special_normal_transform = glm::transpose(inverse_ctm);

        AABB world_bounding_box;

        // Each object sits in the space -0.5 and 0.5 so let's
        // get those in a corner.
        // intuition for corners count from: 000 => 111 in binary => 8
        // -ve <= 0 ; +ve <= 1;
        std::vector<glm::vec3> corners = {
            glm::vec3(-0.5, -0.5, -0.5),
            glm::vec3(-0.5, -0.5, 0.5),
            glm::vec3(-0.5, 0.5, -0.5),
            glm::vec3(-0.5, 0.5, 0.5),
            glm::vec3(0.5, -0.5, -0.5),
            glm::vec3(0.5, -0.5, 0.5),
            glm::vec3(0.5, 0.5, -0.5),
            glm::vec3(0.5, 0.5, 0.5),

        };

        // for each corner, apply the ctm to take it to the
        // world coord and then grow the bounding box by that
        for (const auto &corner : corners)
        {
            // recall ctm is a 4x4 mat, so let's homogeneous corner up
            // recall corners are points so 1 for homogeneous coord
            auto corner_point = ctm * glm::vec4(corner, 1);
            // cast back to a vec 3 for xyz and updating of AABB based of borners..
            // Because of the concept of motion.. when an object moves its box can also move.
            world_bounding_box.update_AABB_for(glm::vec3(corner_point));
            world_bounding_box.update_AABB_for(glm::vec3(corner_point) + shape.primitive.velocity);
        }

        scene_objects_bounding_boxes.push_back(world_bounding_box);

        // textures
        std::optional<std::string> texture_image_name;

        if (shape.primitive.material.textureMap.isUsed)
        {
            // load texture from file
            std::string texture_filename = shape.primitive.material.textureMap.filename;

            // loading is expensive, cache on first load, never load again.
            if (!texture_cache.contains(texture_filename))
            {
                if (const auto file = loadImageFromFile(texture_filename))
                {
                    std::unique_ptr<Image> textured_image(file);
                    texture_cache[texture_filename].push_back(std::move(textured_image));

                    if (mipmap_enabled)
                    {
                        // Downsample until we get a 1x1 image
                        auto curr_width = file->width;
                        auto curr_height = file->height;

                        int level = 1;
                        while (curr_width > 1 || curr_height > 1)
                        {

                            std::unique_ptr<Image> downsampled_texture = downsample_image(file, std::pow(2, level), gaussian_prefilter);

                            curr_width = downsampled_texture->width;
                            curr_height = downsampled_texture->height;

                            texture_cache[texture_filename].push_back(std::move(downsampled_texture));

                            ++level;
                        }
                    }
                }
            }

            // set the outer name if we successfully put it in the cache the firstime
            // or generally already existed and we loaded before...
            if (texture_cache.contains(texture_filename))
            {
                texture_image_name = texture_filename;
            }
        }

        object_render_data_.push_back(ObjectRenderData{
            world_bounding_box,
            getShapeForType(shape.primitive.type),
            ctm,
            inverse_ctm,
            special_normal_transform,
            shape.primitive.material,
            texture_image_name.has_value() ? texture_cache.at(texture_image_name.value())[0].get() : nullptr,
            texture_image_name.has_value() ? &texture_cache.at(texture_image_name.value()) : nullptr});

        // Update the shape for this data to hold its velocity in object space
        // w = 0; cuz diretion.
        object_render_data_.back().shape->shape_velocity = glm::vec3(inverse_ctm * glm::vec4(shape.primitive.velocity, 0.f));
    }

    // Build the volumes ...
    for (const auto &volume_data : metaData.volumes)
    {
        const SceneVolume &v = volume_data.volume;
        Volume volume;
        volume.ctm = volume_data.ctm;
        volume.inverse_ctm = glm::inverse(volume_data.ctm);
        volume.sigma_a = v.sigmaA;
        volume.sigma_s = v.sigmaS;
        volume.g = v.g;
        volume.target_step_size_ = v.step;
        volume.target_light_step_size_ = v.lightStep;
        volume.use_fbm = (v.density.mode == DensityMode::FBM);
        volume.procedural_noise_frequency = v.density.frequency;
        volume.num_octaves = v.density.octaves;
        volume.lunarcity = v.density.lacunarity;
        volume.H_fractal_increments = v.density.H;
        volume.falloff_start = v.density.edge_falloff_start;
        volume.shape_type = v.shape;
        volume.shape = getShapeForType(v.shape);
        volumes_.push_back(std::move(volume));
    }

    // I wonder if I can limit this calculation and construction
    // time to only when acceleration is enabled ...
    bvh_.construct(scene_objects_bounding_boxes);
}

const int &RayTraceScene::width() const
{
    return width_;
}

const int &RayTraceScene::height() const
{
    return height_;
}

const std::vector<ObjectRenderData> &RayTraceScene::getObjectRenderData() const
{
    return object_render_data_;
}

const std::vector<SceneLightData> &RayTraceScene::getLights() const
{
    // Optional TODO: implement the getter or make your own design
    return lights_;
}

const SceneGlobalData &RayTraceScene::getGlobalData() const
{
    // Optional TODO: implement the getter or make your own design
    return global_data_;
}

const Camera &RayTraceScene::getCamera() const
{
    // Optional TODO: implement the getter or make your own design
    return camera_;
}

const std::vector<Volume> &RayTraceScene::getVolumes() const
{
    return volumes_;
}

const BVH &RayTraceScene::getBVH() const
{
    return bvh_;
}

std::unique_ptr<Shape> RayTraceScene::getShapeForType(PrimitiveType type)
{

    switch (type)
    {
    case PrimitiveType::PRIMITIVE_SPHERE:
        return std::make_unique<Sphere>();
    case PrimitiveType::PRIMITIVE_CYLINDER:
        return std::make_unique<Cylinder>();
    case PrimitiveType::PRIMITIVE_CONE:
        return std::make_unique<Cone>();
    case PrimitiveType::PRIMITIVE_CUBE:
        return std::make_unique<Cube>();
    default:
        return nullptr;
    }
}
