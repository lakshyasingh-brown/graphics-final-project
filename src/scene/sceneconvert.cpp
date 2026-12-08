#include "scene/sceneconvert.h"

#include <algorithm>

namespace sceneconvert
{
    float3 toFloat3(const glm::vec3& v) { return make_float3(v.x, v.y, v.z); }
    float3 toFloat3(const glm::vec4& v) { return make_float3(v.x, v.y, v.z); }

    // glm is column-major: m[col][row]
    Mat3x4 toMat3x4(const glm::mat4& m)
    {
        Mat3x4 r;
        r.r0 = make_float4(m[0][0], m[1][0], m[2][0], m[3][0]);
        r.r1 = make_float4(m[0][1], m[1][1], m[2][1], m[3][1]);
        r.r2 = make_float4(m[0][2], m[1][2], m[2][2], m[3][2]);
        return r;
    }

    bool toShapeType(PrimitiveType type, int& out)
    {
        switch (type)
        {
        case PrimitiveType::PRIMITIVE_CUBE:     out = SHAPE_CUBE;     return true;
        case PrimitiveType::PRIMITIVE_CONE:     out = SHAPE_CONE;     return true;
        case PrimitiveType::PRIMITIVE_CYLINDER: out = SHAPE_CYLINDER; return true;
        case PrimitiveType::PRIMITIVE_SPHERE:   out = SHAPE_SPHERE;   return true;
        case PrimitiveType::PRIMITIVE_MANDELBULB: out = SHAPE_MANDELBULB; return true;
        case PrimitiveType::PRIMITIVE_MENGERSPONGE:   out = SHAPE_MENGERSPONGE;   return true;
        default:                                return false;
        }
    }

    GPUMaterial toMaterial(const SceneMaterial& m)
    {
        GPUMaterial g{};
        g.cAmbient     = toFloat3(m.cAmbient);
        g.cDiffuse     = toFloat3(m.cDiffuse);
        g.cSpecular    = toFloat3(m.cSpecular);
        g.shininess    = m.shininess;
        g.cReflective  = toFloat3(m.cReflective);
        g.cTransparent = toFloat3(m.cTransparent);
        g.ior          = m.ior;
        g.blend        = m.blend;

        // sceneconvert can't know which slot the image gets in LaunchParams::textures,
        // so need to start with "no texture".
        // the renderer assigns the index when it loads m.textureMap
        g.textureIndex = -1;
        g.repeat       = make_float2(m.textureMap.repeatU, m.textureMap.repeatV);
        return g;
    }

    GPULight toLight(const SceneLightData& l)
    {
        GPULight g{};
        switch (l.type)
        {
        case LightType::LIGHT_DIRECTIONAL:
            g.type = LIGHTKIND_DIRECTIONAL; break;
        case LightType::LIGHT_SPOT:
            g.type = LIGHTKIND_SPOT;        break;
        case LightType::LIGHT_AREA:
            g.type = LIGHTKIND_AREA;        break;
        default:
            g.type = LIGHTKIND_POINT;       break;
        }
        g.color    = toFloat3(l.color);
        g.function = toFloat3(l.function);
        g.pos      = toFloat3(l.pos);
        g.dir      = toFloat3(l.dir);
        g.penumbra = l.penumbra;
        g.angle    = l.angle;
        g.uvec     = toFloat3(l.uvec);
        g.vvec     = toFloat3(l.vvec);
        g.usteps   = l.type == LightType::LIGHT_AREA ? std::max(1, l.usteps) : 1;
        g.vsteps   = l.type == LightType::LIGHT_AREA ? std::max(1, l.vsteps) : 1;
        return g;
    }


    GPUVolume toVolume(const RenderVolumeData& rv)
    {
        const SceneVolume& v = rv.volume;
        GPUVolume g{};
        toShapeType(v.shape, g.shape_type);
        g.objectToWorld = toMat3x4(rv.ctm);
        g.worldToObject = toMat3x4(glm::inverse(rv.ctm));
        g.sigma_a = v.sigmaA;
        g.sigma_s = v.sigmaS;
        g.g       = v.g;
        g.target_step_size_       = v.step;
        g.target_light_step_size_ = v.lightStep;
        g.use_fbm                    = (v.density.mode == DensityMode::FBM);
        g.procedural_noise_frequency = v.density.frequency;
        g.num_octaves                = v.density.octaves;
        g.lunarcity                  = v.density.lacunarity;
        g.H_fractal_increments       = v.density.H;
        g.falloff_start              = v.density.edge_falloff_start;
        return g;
    }



    GPUGlobalData toGlobalData(const SceneGlobalData& g)
    {
        return GPUGlobalData{g.ka, g.kd, g.ks, g.kt};
    }

    GPUCamera toCamera(const SceneCameraData& c)
    {
        const glm::vec3 look(c.look), up(c.up);
        const glm::vec3 w = -glm::normalize(look);
        const glm::vec3 v = glm::normalize(up - glm::dot(up, w) * w);
        const glm::vec3 u = glm::cross(v, w);

        GPUCamera cam{};
        cam.position    = toFloat3(c.pos);
        cam.u           = toFloat3(u);
        cam.v           = toFloat3(v);
        cam.w           = toFloat3(w);
        cam.heightAngle = c.heightAngle;
        return cam;
    }
}
