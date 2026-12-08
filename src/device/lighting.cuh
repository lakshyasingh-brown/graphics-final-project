#pragma once

// Port of Project 2's shading/lighting.cpp (Phong with attenuation, spot falloff and shadows).

#include "shared/math.cuh"
#include "shared/scenetypes.h"
#include "random.cuh"

namespace lighting
{
    // What a light contributes at a point, before shadows and the BRDF
    struct LightSample
    {
        float3 L;          // unit direction surface -> light
        float  distance;   // how far the shadow ray must reach
        float3 intensity;  // light color after attenuation / spot falloff
    };

    RT_HD float attenuation(const GPULight& light, float distance)
    {
        float c1 = light.function.x, c2 = light.function.y, c3 = light.function.z;
        float denom = c1 + c2 * distance + c3 * distance * distance;
        return fminf(1.f, 1.f / denom);
    }

    // Unit direction and distance from position to a positional light.
    // False if the point sits exactly on the light.
    RT_HD bool directionTo(const GPULight& light, float3 position, float3& L, float& distance)
    {
        float3 toLight = light.pos - position;
        distance = length(toLight);
        if (distance <= 0.f)
            return false;
        L = toLight / distance;
        return true;
    }

    RT_HD bool sampleDirectional(const GPULight& light, LightSample& s)
    {
        if (dot(light.dir, light.dir) <= 0.f)
            return false;
        s.L = normalize(-light.dir);
        s.distance = 1e30f;
        s.intensity = light.color;
        return true;
    }

    RT_HD bool samplePoint(const GPULight& light, float3 position, LightSample& s)
    {
        if (!directionTo(light, position, s.L, s.distance))
            return false;
        s.intensity = attenuation(light, s.distance) * light.color;
        return true;
    }

    // 1 inside the inner cone, smooth falloff across the penumbra; false outside
    RT_HD bool spotFalloff(const GPULight& light, float3 L, float& falloff)
    {
        if (dot(light.dir, light.dir) <= 0.f)
            return false;
        float3 spotDir = normalize(light.dir);

        float thetaOuter = light.angle;
        float thetaInner = fmaxf(0.f, light.angle - light.penumbra);

        // Comparing cosines first so most points are classified without calling acos
        float cosTheta = clampf(dot(-L, spotDir), -1.f, 1.f);
        float cosOuter = cosf(thetaOuter);
        float cosInner = cosf(thetaInner);

        if (cosTheta < cosOuter)
            return false;
        if (cosTheta >= cosInner || thetaOuter <= thetaInner)
        {
            falloff = 1.f;
            return true;
        }

        float theta = acosf(cosTheta);
        float x = (theta - thetaInner) / (thetaOuter - thetaInner);
        falloff = 1.f - (-2.f * x * x * x + 3.f * x * x);
        return true;
    }

    RT_HD bool sampleSpot(const GPULight& light, float3 position, LightSample& s)
    {
        if (!directionTo(light, position, s.L, s.distance))
            return false;
        float falloff;
        if (!spotFalloff(light, s.L, falloff))
            return false;
        s.intensity = attenuation(light, s.distance) * falloff * light.color;
        return true;
    }

    // ---- Area lights (Sam's soft shadows) ----------------------------------------------------

    // Point in cell (u, v) of the rectangle; (ju, jv) is where in the cell, 0.5 = its centre
    RT_HD float3 pointOnArea(const GPULight& light, int u, int v, float ju, float jv)
    {
        return light.pos + ((u + ju) / light.usteps) * light.uvec
                         + ((v + jv) / light.vsteps) * light.vvec;
    }

    // The area light as one point light at a given spot on the rectangle
    RT_HD bool sampleAreaPoint(const GPULight& light, float3 lightPoint, float3 position, LightSample& s)
    {
        float3 toLight = lightPoint - position;
        s.distance = length(toLight);
        if (s.distance <= 0.f)
            return false;
        s.L = toLight / s.distance;
        s.intensity = attenuation(light, s.distance) * light.color;
        return true;
    }

    // Unsampled fallback: a point light at the rectangle's centre (used by volumes)
    RT_HD bool sampleAreaCentre(const GPULight& light, float3 position, LightSample& s)
    {
        return sampleAreaPoint(light, light.pos + 0.5f * light.uvec + 0.5f * light.vvec, position, s);
    }

    RT_HD bool sampleLight(const GPULight& light, float3 position, LightSample& s)
    {
        switch (light.type)
        {
        case LIGHTKIND_DIRECTIONAL: return sampleDirectional(light, s);
        case LIGHTKIND_POINT:       return samplePoint(light, position, s);
        case LIGHTKIND_SPOT:        return sampleSpot(light, position, s);
        case LIGHTKIND_AREA:        return sampleAreaCentre(light, position, s);
        default:                    return false;
        }
    }

    // Diffuse + specular for one unshadowed light
    RT_HD float3 diffuseAndSpecular(const LightSample& light, float3 normal, float3 toCamera,
                                    float3 diffuseColor, const GPUMaterial& material,
                                    const GPUGlobalData& globalData)
    {
        float nDotL = dot(normal, light.L);
        if (nDotL <= 0.f)
            return make_float3(0.f, 0.f, 0.f);

        float3 diffuse = diffuseColor * nDotL;

        // Specular: L points surface -> light, so the incident direction is -L
        float3 R = reflect(-light.L, normal);
        float rDotV = fmaxf(0.f, dot(R, toCamera));

        float3 specular = make_float3(0.f, 0.f, 0.f); //
        if (rDotV > 0)
            specular = globalData.ks * material.cSpecular * powf(rDotV, material.shininess);

        return light.intensity * (diffuse + specular);
    }

    // Diffuse + specular from an area light with soft shadows (Sam's RayTracer::phong):
    // every sample is a point light on the rectangle with its own shadow ray, and the light's
    // contribution is the shading averaged over the samples, scaled by the fraction that is visible.
    //   areaSamples <= 0 (or no rng): Sam's full grid, one jittered point per cell, every frame
    //   areaSamples  > 0            : that many random cells per frame; accumulation averages them
    template <typename OcclusionFn>
    RT_HD float3 areaLight(const GPULight& light, float3 position, float3 shadowOrigin,
                           float3 normal, float3 toCamera, float3 diffuseColor,
                           const GPUMaterial& material, const GPUGlobalData& globalData,
                           const OcclusionFn& isOccluded, rng::Rng* rng, int areaSamples)
    {
        const int  cells    = light.usteps * light.vsteps;
        const bool fullGrid = areaSamples <= 0 || rng == nullptr;
        const int  samples  = fullGrid ? cells : areaSamples;

        float3 shaded  = make_float3(0.f, 0.f, 0.f);
        int    visible = 0;
        for (int k = 0; k < samples; ++k)
        {
            const int cell = fullGrid ? k : min(static_cast<int>(rng->next() * cells), cells - 1);
            const float ju = rng ? rng->next() : 0.5f;   // jitter inside the cell (Sam's AREA_LIGHT_JITTER)
            const float jv = rng ? rng->next() : 0.5f;

            LightSample s;
            if (!sampleAreaPoint(light, pointOnArea(light, cell % light.usteps, cell / light.usteps, ju, jv),
                                 position, s))
                continue;

            if (!isOccluded(shadowOrigin, s.L, s.distance))
                ++visible;
            shaded += diffuseAndSpecular(s, normal, toCamera, diffuseColor, material, globalData);
        }

        // Sam's weighting: (visible / N) * (sum of shading / N)
        const float n = static_cast<float>(samples);
        return (visible / n) / n * shaded;
    }

    // Ambient + diffuse + specular from every light.
    // pass a lambda that always returns false to turn shadows off.
    //   rng / areaSamples: area-light sampling (see areaLight); nullptr = unjittered full grid
    template <typename OcclusionFn>
    RT_HD float3 phong(float3 position, float3 normal, float3 toCamera,
                       const GPUMaterial& material, const GPUGlobalData& globalData,
                       const GPULight* lights, int numLights,
                       const OcclusionFn& isOccluded,
                       float3 textureColor = make_float3(0.f, 0.f, 0.f),
                       rng::Rng* rng = nullptr, int areaSamples = 0)
    {
        normal   = normalize(normal);
        toCamera = normalize(toCamera);

        // If we hit the back side of a surface, flip the normal to face the viewer
        if (dot(normal, toCamera) < 0.f)
            normal = -normal;

        // Diffuse color: lerp between the material's diffuse and the texture color
        float3 materialDiffuse = globalData.kd * material.cDiffuse;
        float3 diffuseColor = (1.f - material.blend) * materialDiffuse + material.blend * textureColor;

        float3 illumination = globalData.ka * material.cAmbient;

        const float3 shadowOrigin = position + rt::RAY_OFFSET * normal;
        for (int i = 0; i < numLights; ++i)
        {
            if (lights[i].type == LIGHTKIND_AREA)
            {
                illumination += areaLight(lights[i], position, shadowOrigin, normal, toCamera,
                                          diffuseColor, material, globalData, isOccluded, rng, areaSamples);
                continue;
            }

            LightSample s;
            if (!sampleLight(lights[i], position, s) || isOccluded(shadowOrigin, s.L, s.distance))
                continue;
            illumination += diffuseAndSpecular(s, normal, toCamera, diffuseColor, material, globalData);
        }
        return illumination;
    }
}
