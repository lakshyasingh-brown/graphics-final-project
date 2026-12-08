#pragma once

// Host-side helpers that turn the parsed scene (glm types) into the plain GPU structs
// in shared/scenetypes.h.

#include <glm/glm.hpp>

#include "scene/sceneparser.h"
#include "shared/scenetypes.h"

namespace sceneconvert
{
    float3 toFloat3(const glm::vec3& v);
    float3 toFloat3(const glm::vec4& v);

    // glm::mat4 (column-major) -> row-major affine 3x4
    Mat3x4 toMat3x4(const glm::mat4& m);

    // False for primitives with no GPU equivalent (meshes)
    bool toShapeType(PrimitiveType type, int& out);

    GPUMaterial   toMaterial(const SceneMaterial& m);
    GPULight      toLight(const SceneLightData& l);
    GPUGlobalData toGlobalData(const SceneGlobalData& g);

    GPUVolume toVolume(const RenderVolumeData& v);

    // Same basis as Camera::computeView in Project 2
    GPUCamera toCamera(const SceneCameraData& c);
}
