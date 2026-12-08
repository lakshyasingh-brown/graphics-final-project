#include "raytracer.h"
#include <iostream>
#include "utils/ray.h"
#include <thread>
#include <vector>
#include <functional>
#include <glm/gtc/constants.hpp>

#include "raytrace_utils.h"

// DEBUG
#include "utils/mippalette.h"

RayTracer::RayTracer(Config config) : m_config(config)
{
    if (m_config.enableSuperSample)
    {
        m_samples_per_pixel_side = std::ceil(std::sqrt(m_config.samplesPerPixel));
    }
}

void RayTracer::render(RGBA *imageData, const RayTraceScene &scene)
{
    auto before = std::chrono::steady_clock::now();
    if (m_config.enableParallelism)
    {
        render_parallel(imageData, scene);
    }
    else
    {
        render_non_parallel(imageData, scene);
    }
    auto after = std::chrono::steady_clock::now();

    auto time = std::chrono::duration_cast<std::chrono::milliseconds>(after - before).count();

    std::cout << "Rendering, (RayTracing) took:" << time << " ms" << std::endl;
}

void RayTracer::render_non_parallel(RGBA *imageData, const RayTraceScene &scene)
{
    // Render all rows
    render_row_chunk(0, scene.height(), imageData, scene);
}

void RayTracer::render_parallel(RGBA *imageData, const RayTraceScene &scene)
{
    std::vector<std::thread> render_threads;

    int last_stop = 0;

    int rows_per_thread = scene.height() / THREAD_COUNT;
    for (int i = 0; i < THREAD_COUNT - 1; ++i)
    {

        int stop = (i + 1) * rows_per_thread;
        // Issue here passing scene as a reference
        // Tried passing in scene as is without cref but compiler nagged.
        // Have to wrap around with std::cref from functional module...
        // How is lifetime risk managed: we wait for all threads to finish before returning to caller.
        render_threads.push_back(std::thread(&RayTracer::render_row_chunk, this, last_stop, stop, imageData, std::cref(scene)));
        last_stop = stop;
    }

    // Final thread handles the rest ...
    render_threads.push_back(std::thread(&RayTracer::render_row_chunk, this, last_stop, scene.height(), imageData, std::cref(scene)));

    // Essentially how lifetime is managed. We wait for all threads to finish before returning to caller.
    // so passing in the cref is "fine" ...
    for (auto &thread : render_threads)
    {
        thread.join();
    }
}

glm::vec4 RayTracer::trace_ray(const Ray &ray, const RayDifferentials &ray_differentials, int depth, const RayTraceScene &scene)
{
    // Go through each object, if there's a shape for that object
    // Then call intersect to find points of intersection
    std::optional<Hit> hit = search_scene_for_object_hit(ray, std::numeric_limits<float>::infinity(), scene);

    // Get Normal and Color.
    // Steps to getting normal:
    // Get normal in object space, transform it (specially) in world space.
    // has value, that means something was hit
    glm::vec4 color{0, 0, 0, 1};
    if (hit.has_value())
    {

        // Build both object ray and moved ray to simulate motion
        // static objects no effect had here.
        Ray obj_ray{hit->object->inverse_ctm * ray.pos, hit->object->inverse_ctm * ray.dir, ray.time};
        Ray moved = hit->object->shape->ray_at_time(obj_ray);

        // object space hit point
        // Recall, ray = P + td.
        // we found t, so the hit point will literally be rays pos + t*ray's dir
        glm::vec3 object_hit_point = moved.pos + hit->t * (moved.dir);

        // Give me the normal at that point in object space:
        // maybe assert that first_object is not nullptr;
        glm::vec3 normal_at_hit_point_obj_space = hit->object->shape->get_normal_at(object_hit_point);

        // trasform normal specially from object space to world space
        glm::vec3 normal_at_hit_point_world_space = hit->object->normal_to_world_special_matrix * normal_at_hit_point_obj_space;

        float normal_length = glm::length(normal_at_hit_point_world_space);

        normal_at_hit_point_world_space = glm::normalize(normal_at_hit_point_world_space);

        glm::vec3 shading_normal_world_space = normal_at_hit_point_world_space;

        // Find where where the ray and normal point,
        // same direction? seeing inside a surface ...
        if (glm::dot(normal_at_hit_point_world_space, glm::vec3(ray.dir)) > 0)
        {
            shading_normal_world_space *= -1;
        }

        // getting dP/dx
        glm::vec3 partial_P_partial_x(0);
        glm::vec3 partial_P_partial_y(0);
        glm::vec3 partial_P_partial_x_obj(0);
        glm::vec3 partial_P_partial_y_obj(0);

        glm::vec3 partial_dHat_partial_x(0);
        glm::vec3 partial_dHat_partial_y(0);

        glm::vec3 partial_N_partial_x(0);
        glm::vec3 partial_N_partial_y(0);

        glm::vec3 D = glm::vec3(ray.dir);
        float N_dot_D = glm::dot(normal_at_hit_point_world_space, D);

        glm::vec3 dHat = glm::normalize(D);
        float length_of_D = glm::length(D);

        if (m_config.enableMipMapping)
        {
            // From the slides dt/dx, algo and Ighehy
            // especially when p0 is not at the eye.
            // float partial_t_partial_x = -hit->t * glm::dot(normal_at_hit_point_world_space, ray_differentials.partial_d_partial_x);

            float partial_t_partial_x = -(glm::dot(normal_at_hit_point_world_space, ray_differentials.partial_p_partial_x) +
                                          hit->t * glm::dot(normal_at_hit_point_world_space, ray_differentials.partial_d_partial_x));
            partial_t_partial_x /= N_dot_D;

            // float partial_t_partial_y = -hit->t * glm::dot(normal_at_hit_point_world_space, ray_differentials.partial_d_partial_y);

            float partial_t_partial_y = -(glm::dot(normal_at_hit_point_world_space, ray_differentials.partial_p_partial_y) +
                                          hit->t * glm::dot(normal_at_hit_point_world_space, ray_differentials.partial_d_partial_y));
            partial_t_partial_y /= N_dot_D;

            // From P = p0 + td
            // Now for dP/dx = dp0/dx + t*d(dir)/dx + dir*d(t)/dx
            // partial_P_partial_x = hit->t * ray_differentials.partial_d_partial_x + D*partial_t_partial_x;
            partial_P_partial_x = ray_differentials.partial_p_partial_x + hit->t * ray_differentials.partial_d_partial_x + D * partial_t_partial_x;
            // partial_P_partial_y = hit->t * ray_differentials.partial_d_partial_y + D*partial_t_partial_y;
            partial_P_partial_y = ray_differentials.partial_p_partial_y + hit->t * ray_differentials.partial_d_partial_y + D * partial_t_partial_y;

            // The partials are in are in world space, we need to take
            // them to object space for multiplying with other terms
            partial_P_partial_x_obj = hit->object->inverse_ctm * glm::vec4(partial_P_partial_x, 0.f);
            partial_P_partial_y_obj = hit->object->inverse_ctm * glm::vec4(partial_P_partial_y, 0.f);

            partial_dHat_partial_x = (ray_differentials.partial_d_partial_x - glm::dot(dHat, ray_differentials.partial_d_partial_x) * dHat) / length_of_D;
            partial_dHat_partial_y = (ray_differentials.partial_d_partial_y - glm::dot(dHat, ray_differentials.partial_d_partial_y) * dHat) / length_of_D;

            glm::vec3 partial_n_partial_x_world = hit->object->normal_to_world_special_matrix * hit->object->shape->get_partial_normal(object_hit_point, partial_P_partial_x_obj);
            partial_N_partial_x = (partial_n_partial_x_world - glm::dot(normal_at_hit_point_world_space, partial_n_partial_x_world) * normal_at_hit_point_world_space) / normal_length;

            glm::vec3 partial_n_partial_y_world = hit->object->normal_to_world_special_matrix * hit->object->shape->get_partial_normal(object_hit_point, partial_P_partial_y_obj);
            partial_N_partial_y = (partial_n_partial_y_world - glm::dot(normal_at_hit_point_world_space, partial_n_partial_y_world) * normal_at_hit_point_world_space) / normal_length;
        }

        if (m_config.onlyRenderNormals)
        {
            auto normalize_color = [](float value)
            {
                return (value + 1) / 2.0f;
            };

            color = glm::vec4{normalize_color(normal_at_hit_point_world_space[0]),
                              normalize_color(normal_at_hit_point_world_space[1]),
                              normalize_color(normal_at_hit_point_world_space[2]),
                              1};
        }
        else
        {
            glm::vec3 world_hit_point = ray.pos + hit->t * ray.dir;
            // flipped because it makes math calc easier, so the
            // model treats incoming ray as traveling from surface
            // to eye. Not just subtracting eye from pos bcus of
            // non primary rays
            glm::vec3 incoming_ray = -ray.dir;
            incoming_ray = glm::normalize(incoming_ray);

            glm::vec4 object_diffuse_contr = (scene.getGlobalData().kd * hit->object->material.cDiffuse);

            if (m_config.enableTextureMap && hit->object->texture_image)
            {

                float mip_level = 0;
                MipSelection mip_selection;
                // Now calculate dt/dx, now that we have a hit and mipmap is enabled
                if (m_config.enableMipMapping && hit->object->texture_mip_levels)
                {

                    // get the du/dP and dv/dP;
                    auto [partial_u_partial_P, partial_v_partial_P] = hit->object->shape->get_partial_uv_partial_p_gradients(object_hit_point);

                    // let's get du/dx by taking the dot prod of dP/dx and du/dP
                    // same for dv/dx ...
                    float partial_u_partial_dx = glm::dot(partial_P_partial_x_obj, partial_u_partial_P);
                    float partial_v_partial_dx = glm::dot(partial_P_partial_x_obj, partial_v_partial_P);

                    // Same for du/dy and dv/dy
                    float partial_u_partial_dy = glm::dot(partial_P_partial_y_obj, partial_u_partial_P);
                    float partial_v_partial_dy = glm::dot(partial_P_partial_y_obj, partial_v_partial_P);

                    // Texture scale:
                    // Finally the trival one ds/du=> in texture image itself
                    // ds/du is just the width of the texture and dt/d is just the texture height
                    // In the context of (s,t)
                    // s = u*W*repeatU so ds/du => W*repeatU
                    // like wise t = v*H*repeatV, so dt/dv => H*repeatV
                    const Image *base_texture = hit->object->texture_image;
                    float texture_width = base_texture->width * hit->object->material.textureMap.repeatU;
                    float texture_height = base_texture->height * hit->object->material.textureMap.repeatV;

                    // Side Lengths:
                    // L2 norm from slides
                    float x_side = glm::length(glm::vec2(texture_width * partial_u_partial_dx, texture_height * partial_v_partial_dx));
                    float y_side = glm::length(glm::vec2(texture_width * partial_u_partial_dy, texture_height * partial_v_partial_dy));

                    // Levels Slide 39-43; AntiAliasing III
                    float scale_factor = std::max(x_side, y_side);

                    if (scale_factor <= 1)
                    {
                        mip_level = 0;
                    }
                    else
                    {
                        mip_level = std::min(std::log2(scale_factor), (float)hit->object->texture_mip_levels->size() - 1);
                    }

                    int lower_level = glm::clamp((int)std::floor(mip_level), 0, (int)hit->object->texture_mip_levels->size() - 1);
                    int higher_level = glm::clamp((int)std::ceil(mip_level), 0, (int)hit->object->texture_mip_levels->size() - 1);

                    float alpha = mip_level - lower_level;

                    mip_selection = MipSelection{lower_level, higher_level, alpha};
                }

                auto uv = hit->object->shape->get_uv_at(object_hit_point);
                auto texel = sample_texture(uv, *hit->object, mip_selection);

                object_diffuse_contr = (1 - hit->object->material.blend) * object_diffuse_contr + hit->object->material.blend * texel;
            }

            color = phong(world_hit_point,
                          shading_normal_world_space,
                          incoming_ray,
                          hit->object->material,
                          object_diffuse_contr,
                          scene.getLights(),
                          scene, ray.time);

            if (m_config.enableReflection && hit->object->material.cReflective != glm::vec4(0) && depth < m_config.maxRecursiveDepth)
            {
                auto reflective_ray_origin = world_hit_point + EPSILON * shading_normal_world_space;
                auto reflective_ray_dir = getReflectedRay(shading_normal_world_space, incoming_ray);
                Ray reflected_ray{glm::vec4(reflective_ray_origin, 1), glm::vec4(reflective_ray_dir, 0), ray.time};

                // Just differentiate how you define the reflected ray ...
                // so differentiating partial_Reflection_ w.r.t partial x and y

                glm::vec3 partial_Ns_partial_x = partial_N_partial_x;
                glm::vec3 partial_Ns_partial_y = partial_N_partial_y;

                // flip normal if necessary ...
                // Need intuition locked in here...
                // but essentially if we flipped the normal earlier for back plate
                // we should flip the derivative too
                if (glm::dot(shading_normal_world_space, normal_at_hit_point_world_space) < 0)
                {
                    partial_Ns_partial_x *= -1;
                    partial_Ns_partial_y *= -1;
                }

                glm::vec3 partial_R_partial_x = partial_dHat_partial_x;
                partial_R_partial_x -= 2.f * glm::dot(partial_dHat_partial_x, shading_normal_world_space) * shading_normal_world_space;
                partial_R_partial_x -= 2.f * glm::dot(dHat, partial_Ns_partial_x) * shading_normal_world_space;
                partial_R_partial_x -= 2.f * glm::dot(dHat, shading_normal_world_space) * partial_Ns_partial_x;

                glm::vec3 partial_R_partial_y = partial_dHat_partial_y;
                partial_R_partial_y -= 2.f * glm::dot(partial_dHat_partial_y, shading_normal_world_space) * shading_normal_world_space;
                partial_R_partial_y -= 2.f * glm::dot(dHat, partial_Ns_partial_y) * shading_normal_world_space;
                partial_R_partial_y -= 2.f * glm::dot(dHat, shading_normal_world_space) * partial_Ns_partial_y;

                RayDifferentials reflected_ray_differentials{partial_P_partial_x, partial_P_partial_y, partial_R_partial_x, partial_R_partial_y};
                auto reflected_color = trace_ray(reflected_ray, m_config.fullRayDifferentials ? reflected_ray_differentials : ray_differentials, depth + 1, scene);

                color += (scene.getGlobalData().ks * hit->object->material.cReflective * reflected_color);
            }

            if (m_config.enableRefraction && hit->object->material.cTransparent != glm::vec4(0) && depth < m_config.maxRecursiveDepth)
            {

                // note we model the incident as pointing toward the surface
                float cos_theta = glm::dot(incoming_ray, normal_at_hit_point_world_space);

                // This assumes we're entering the medium from air...
                // cos theta will tell us otherwise ...
                // but if we're entering,
                // so normal is "pointing out of surface" i.e. "as is"
                // ratio == air/medium
                auto refracted_normal = normal_at_hit_point_world_space;
                float refraction_index_ratio = 1 / hit->object->material.ior;

                glm::vec3 partial_refracted_N_partial_x = partial_N_partial_x;
                glm::vec3 partial_refracted_N_partial_y = partial_N_partial_y;

                if (cos_theta < 0)
                {
                    // leaving medium back to air
                    // so normal is point out of the other end of the surface i.e. "opp dir"
                    // ratio == medium/air
                    refracted_normal *= -1;
                    partial_refracted_N_partial_x *= -1;
                    partial_refracted_N_partial_y *= -1;

                    refraction_index_ratio = hit->object->material.ior;
                }

                std::optional<glm::vec3> refracted_ray_dir = getRefractedRay(refracted_normal, incoming_ray, refraction_index_ratio);

                if (refracted_ray_dir.has_value())
                {
                    // nudge this ray into the medium
                    auto refractive_ray_origin = world_hit_point - EPSILON * refracted_normal;

                    Ray refracted_ray{glm::vec4(refractive_ray_origin, 1), glm::vec4(refracted_ray_dir.value(), 0), ray.time};

                    float dHat_dot_N = glm::dot(dHat, refracted_normal);

                    float cos_transmitted_squared = 1.f - refraction_index_ratio * refraction_index_ratio * (1.f - dHat_dot_N * dHat_dot_N);
                    float cos_transmitted = std::max(std::sqrt(cos_transmitted_squared), 1e-6f);
                    float normal_scale = refraction_index_ratio * dHat_dot_N + cos_transmitted;

                    // For x
                    float partial_dHat_dot_N_partial_x = glm::dot(partial_dHat_partial_x, refracted_normal);
                    partial_dHat_dot_N_partial_x += glm::dot(dHat, partial_refracted_N_partial_x);

                    float partial_normal_scale_partial_x = (refraction_index_ratio + refraction_index_ratio * refraction_index_ratio * dHat_dot_N / cos_transmitted) * partial_dHat_dot_N_partial_x;

                    glm::vec3 partial_T_partial_x = refraction_index_ratio * partial_dHat_partial_x;

                    partial_T_partial_x -= partial_normal_scale_partial_x * refracted_normal;

                    partial_T_partial_x -= normal_scale * partial_refracted_N_partial_x;

                    // For y
                    float partial_dHat_dot_N_partial_y = glm::dot(partial_dHat_partial_y, refracted_normal);
                    partial_dHat_dot_N_partial_y += glm::dot(dHat, partial_refracted_N_partial_y);

                    float partial_normal_scale_partial_y = (refraction_index_ratio + refraction_index_ratio * refraction_index_ratio * dHat_dot_N / cos_transmitted) * partial_dHat_dot_N_partial_y;

                    glm::vec3 partial_T_partial_y = refraction_index_ratio * partial_dHat_partial_y;

                    partial_T_partial_y -= partial_normal_scale_partial_y * refracted_normal;

                    partial_T_partial_y -= normal_scale * partial_refracted_N_partial_y;

                    RayDifferentials refracted_ray_differentials{partial_P_partial_x, partial_P_partial_y, partial_T_partial_x, partial_T_partial_y};

                    auto refracted_color = trace_ray(refracted_ray, m_config.fullRayDifferentials ? refracted_ray_differentials : ray_differentials, depth + 1, scene);
                    if (cos_theta < 0)
                    {
                        // leaving the medium, just add what the ray sees, no phong or reflection ...
                        // no scaling of transparency either, just vanilla.
                        // ask TA more ab this.
                        color = refracted_color;
                    }
                    else
                    {
                        color += (scene.getGlobalData().kt * hit->object->material.cTransparent * refracted_color);
                    }
                }
            }
        }
    }

    // Volumes: find every volume this ray passes through, then composite
    // them back to front (farthest first), so each nearer volume uses the
    // farther ones (and the surface) as its background.
    struct VolumeSpan
    {
        const Volume *volume;
        float t0;
        float t1;
    };
    std::vector<VolumeSpan> spans;

    for (const Volume &volume : scene.getVolumes())
    {
        // Right before we return the color for surfaces,
        // we do a volmetric rendering ting.
        float t0;
        float t1;

        if (!volume.intersectRange(ray, t0, t1))
        {
            continue;
        }

        // If there was a hit volume wise

        // Check the relationship btwn the surface hit and volume

        if (hit.has_value())
        {

            // 1. Relationship #1:
            // surface was in front of volume, since surface is fully
            // opaque, the volume has no contribution to any color
            if (hit->t <= t0)
            {
                continue;
            }

            // 2. Relationship #2:
            // surface could be submerged between volume i.e.
            // in volume t0, surface volume t1.
            // Update vol's t1 to be min btwn the t1 and surfacest
            t1 = std::min(t1, hit->t);
        }

        spans.push_back(VolumeSpan{&volume, t0, t1});
    }

    // farthest entry first
    std::sort(spans.begin(), spans.end(),
              [](const VolumeSpan &a, const VolumeSpan &b)
              { return a.t0 > b.t0; });

    for (const VolumeSpan &span : spans)
    {
        color = span.volume->shade(ray, span.t0, span.t1, color, scene.getLights());
    }

    return color;
}

std::optional<Hit> RayTracer::search_scene_for_object_hit(const Ray &ray, float radius, const RayTraceScene &scene)
{
    std::optional<Hit> hit;

    if (m_config.enableAcceleration)
    {
        hit = bvh_traverse(scene.getBVH().root.get(),
                           ray, scene.getObjectRenderData(),
                           radius);
    }
    else
    {
        hit = vanilla_linear_object_traverse(ray, scene.getObjectRenderData());

        // if there was a hit but it was farther out than our radius,
        // it's not a valid hit..
        if (hit.has_value() && hit.value().t >= radius)
        {
            hit = std::nullopt;
        }
    }

    return hit;
}

const glm::vec3 RayTracer::getReflectedRay(glm::vec3 normal, glm::vec3 light_direction) const
{
    glm::vec3 R = (2 * glm::dot(normal, light_direction) * normal) - light_direction;
    return R;
}

const std::optional<glm::vec3> RayTracer::getRefractedRay(glm::vec3 normal, glm::vec3 incident_ray, float refraction_index_ratio) const
{

    // Get the cos_theta (cosine of angle between normal and incident ray)
    // recall we model the incident ray as pointing back to the eye in this codebase
    auto cos_i = glm::dot(normal, incident_ray);

    // will explain this in submission handout but
    // tldr: every ray is a combination of a parallel aspect and perpendicular aspect
    // k helps us with one of those aspects. (dealing with units here btw)
    float k = 1 - std::pow(refraction_index_ratio, 2) * (1 - std::pow(cos_i, 2));

    // k < 0 means light didn't leave, sin_theta_r greater than one
    // it reflects internally.
    if (k < 0)
    {
        return std::nullopt;
    }

    return -(refraction_index_ratio * incident_ray) + (((refraction_index_ratio * cos_i) - std::sqrt(k)) * normal);
}

glm::vec4 RayTracer::get_texel_for_uv(glm::vec2 uv, const Image *texture_image, float m, float n)
{

    // clamping to 0,1
    uv = glm::clamp(uv, 0.f, 1.f);

    int width = texture_image->width;
    int height = texture_image->height;

    if (m_config.textureFilterType == TextureFilterType::Nearest)
    {
        // from algo section
        int col = std::floor(uv[0] * m * width);
        int row = std::floor((1 - uv[1]) * n * height);

        if (col == m * width)
        {
            col -= 1;
        }

        if (row == n * height)
        {
            row -= 1;
        }

        col = col % width;
        row = row % height;

        RGBA color = texture_image->data[row * width + col];

        return glm::vec4{
            color.r / 255.0f,
            color.g / 255.0f,
            color.b / 255.0f, 1};
    }
    else if (m_config.textureFilterType == TextureFilterType::Bilinear)
    {

        return sample_bilinear(uv, texture_image, m, n);
    }
    else if (m_config.textureFilterType == TextureFilterType::Trilinear)
    {
        // Trilinear
        return glm::vec4{0, 0, 0, 1};
    }
    else
    {
        // Safety, should be not reached
        return glm::vec4{0, 0, 0, 1};
    }
}

glm::vec4 RayTracer::sample_bilinear(glm::vec2 uv, const Image *texture_image, float m, float n)
{

    int width = texture_image->width;
    int height = texture_image->height;

    // Need stronger intuition for 0.5
    // But essentially it's to center the hit around two whole number texels
    // sorta equidistant to the point when we do floor and +1.

    float x = (uv[0] * m * width) - 0.5;
    int x1 = std::floor(x);
    int x2 = x1 + 1;
    float tx = (float)(x - x1) / (x2 - x1);

    if (x1 < 0)
    {
        x1 = 0;
    }
    if (x2 == m * width)
    {
        x2 -= 1;
    }

    float y = ((1 - uv[1]) * n * height) - 0.5;
    int y1 = std::floor(y);
    int y2 = y1 + 1;
    float ty = (float)(y - y1) / (y2 - y1);
    if (y1 < 0)
    {
        y1 = 0;
    }
    if (y2 == n * height)
    {
        y2 -= 1;
    }

    x1 = x1 % width;
    x2 = x2 % width;
    y1 = y1 % height;
    y2 = y2 % height;

    glm::vec4 texelx1y1 = glm::vec4{
        texture_image->data[y1 * width + x1].r / 255.0f,
        texture_image->data[y1 * width + x1].g / 255.0f,
        texture_image->data[y1 * width + x1].b / 255.0f, 1};

    glm::vec4 texelx2y1 = glm::vec4{
        texture_image->data[y1 * width + x2].r / 255.0f,
        texture_image->data[y1 * width + x2].g / 255.0f,
        texture_image->data[y1 * width + x2].b / 255.0f, 1};

    glm::vec4 texelx1y2 = glm::vec4{
        texture_image->data[y2 * width + x1].r / 255.0f,
        texture_image->data[y2 * width + x1].g / 255.0f,
        texture_image->data[y2 * width + x1].b / 255.0f, 1};

    glm::vec4 texelx2y2 = glm::vec4{
        texture_image->data[y2 * width + x2].r / 255.0f,
        texture_image->data[y2 * width + x2].g / 255.0f,
        texture_image->data[y2 * width + x2].b / 255.0f, 1};

    glm::vec4 color1 = ((1 - tx) * texelx1y1) + (tx * texelx2y1);
    glm::vec4 color2 = ((1 - tx) * texelx1y2) + (tx * texelx2y2);

    glm::vec4 color = ((1 - ty) * color1) + ty * color2;

    return color;
}

glm::vec4 RayTracer::sample_texture(glm::vec2 uv, const ObjectRenderData &object, const MipSelection &mip_selection)
{

    float m = object.material.textureMap.repeatU;
    float n = object.material.textureMap.repeatV;

    // DEBUG
    // DEBUG: show the chosen mip level(s) as flat palette colors (handout Figures 12-13)
    if (m_config.mipDebugColors && m_config.enableMipMapping)
    {
        auto get_color = [](int level) -> glm::vec4
        {
            const QColor &c = mipPalette[std::min(level, (int)mipPalette.size() - 1)];
            return glm::vec4(c.redF(), c.greenF(), c.blueF(), 1.f);
        };

        if (m_config.textureFilterType == TextureFilterType::Trilinear)
        {
            // same alpha blend as the real trilinear lookup (slide 44)
            return (1.f - mip_selection.alpha) * get_color(mip_selection.lower) + mip_selection.alpha * get_color(mip_selection.higher);
        }
        // bilinear-mipmap: the single (ceil) level
        return get_color(mip_selection.higher);
    }

    if (!m_config.enableMipMapping)
    {
        return get_texel_for_uv(uv, object.texture_image, m, n);
    }
    else if (m_config.textureFilterType == TextureFilterType::Bilinear)
    {
        return sample_bilinear(uv, (*object.texture_mip_levels)[mip_selection.higher].get(), m, n);
    }
    else
    {
        // Trilinear
        const auto &levels = *object.texture_mip_levels;

        // Select the two levels of mip maps
        const auto &level_0 = levels[mip_selection.lower];
        const auto &level_1 = levels[mip_selection.higher];

        glm::vec4 color0 = sample_bilinear(uv, level_0.get(), m, n);

        // Be smart: If alpha is small enough or lower is equal to higher, just return color 0
        // w/out calculating color1
        if (mip_selection.alpha < EPSILON || mip_selection.lower == mip_selection.higher)
        {
            return color0;
        }

        glm::vec4 color1 = sample_bilinear(uv, level_1.get(), m, n);
        return (1.f - mip_selection.alpha) * color0 + (mip_selection.alpha * color1);
    }
}

glm::vec4 RayTracer::phong(glm::vec3 position,
                           glm::vec3 normal,
                           glm::vec3 directionToCamera,
                           const SceneMaterial &material,
                           glm::vec4 object_diffuse_contr,
                           const std::vector<SceneLightData> &lights,
                           const RayTraceScene &scene,
                           float time)
{

    // Normalizing directions
    normal = glm::normalize(normal);
    directionToCamera = glm::normalize(directionToCamera);

    // Output illumination (we can ignore opacity)
    glm::vec4 illumination(0, 0, 0, 1);

    // Ambient: (k_a)(O_a_lambda)
    glm::vec4 ambient = scene.getGlobalData().ka * material.cAmbient;
    glm::vec4 diffuse(0, 0, 0, 1);
    glm::vec4 specular(0, 0, 0, 1);

    // checks if light sample is fully visible at a given point
    auto is_visible = [&scene, &position, &normal, &time, this](IncidentLightInfo incident_info) -> bool
    {
        // let's nudge off the normal so we're guaranteed to be off
        // the surface no matter the angle.

        glm::vec3 shadow_origin = position + EPSILON * normal;
        Ray shadow_ray{glm::vec4(shadow_origin, 1), glm::vec4(incident_info.direction, 0), time};

        std::optional<Hit> hit = search_scene_for_object_hit(shadow_ray, incident_info.distance, scene);

        // A hit means it's blocked from light source,
        // no hit means it's visible...
        return hit == std::nullopt;
    };

    // Sampling of lights for Area lights, other lights take a single sample
    // idea of area lights is to take multiple samples and average them.
    // this function returns all samples of a given light type.
    // I view Area Light as a bunch of point lights masquerading as one in a
    // given area.
    auto get_light_samples = [&](const SceneLightData &light) -> std::vector<SceneLightData>
    {
        if (light.type != LightType::LIGHT_AREA)
        {
            return {light};
        }
        std::vector<SceneLightData> cells;
        cells.reserve(light.usteps * light.vsteps);
        for (int v = 0; v < light.vsteps; v++)
        {
            for (int u = 0; u < light.usteps; u++)
            {
                SceneLightData cell = light;
                cell.type = LightType::LIGHT_POINT;
                cell.pos = glm::vec4(point_on_light(light, u, v, AREA_LIGHT_JITTER), 1.f);
                cells.push_back(cell);
            }
        }
        return cells;
    };

    // Returns intensity of ligt at a given point or in this case list of samples
    // 0 -> no light (shadows) baby
    // 1 -> full light
    auto intensity_at = [&](const std::vector<SceneLightData> &samples) -> float
    {
        // Just give me full light if shadowing isn't enabled.
        if (!m_config.enableShadow)
        {
            return 1.f;
        }
        int visible = 0;
        // increase visibility for each sample
        for (const auto &sample : samples)
        {
            if (is_visible(get_incident_light_info_for(sample, position)))
            {
                visible++;
            }
        }

        // return the average of samples
        return (float)visible / (float)samples.size();
    };

    auto shade = [&](const SceneLightData &light, float weight)
    {
        auto incident_info = get_incident_light_info_for(light, position);

        // No negatives here
        float light_on_surface_area = std::max(0.f, glm::dot(normal, incident_info.direction));
        glm::vec4 curr_diffuse = (incident_info.attenuation * light.color) * (object_diffuse_contr)*light_on_surface_area;
        diffuse += weight * curr_diffuse;

        // Add the specular term
        // Calculating R from slides, need to be stronger intuition-wise in this lowkey
        glm::vec3 reflected_ray = getReflectedRay(normal, incident_info.direction);
        float closeness_to_eye = std::max(0.f, glm::dot(reflected_ray, directionToCamera));
        closeness_to_eye = std::pow(closeness_to_eye, material.shininess);

        // Remember to consider the case of a surface facing away from a light source. that's why ternary
        glm::vec4 curr_specular = light_on_surface_area == 0.f ? glm::vec4(0) : (incident_info.attenuation * light.color) * (scene.getGlobalData().ks * material.cSpecular) * closeness_to_eye;
        specular += weight * curr_specular;
    };

    for (const SceneLightData &light : lights)
    {
        std::vector<SceneLightData> samples = get_light_samples(light);
        float intensity = intensity_at(samples);

        // Fully in shadow, no intensity let's just contiue
        // since this light has no contribution to the shades
        if (intensity == 0.f)
        {
            continue;
        }

        // Light weight as a result of all samples
        float weight = intensity / (float)samples.size();

        for (const auto &sample : samples)
        {
            shade(sample, weight);
        }
    }

    illumination += ambient + diffuse + specular;

    return illumination;
}

void RayTracer::render_row_chunk(int start, int stop, RGBA *imageData, const RayTraceScene &scene)
{
    // Note that we're passing `data` as a pointer (to its first element)
    // Recall from Lab 1 that you can access its elements like this: `data[i]`
    auto &camera = scene.getCamera();

    // from lab 4:
    auto toRGBA = [](const glm::vec4 &illumination) -> RGBA
    {
        // have a lambda that does clamping
        // bound it to 0,1 first then linearly scale to 255
        auto get_pixel_color = [](float illumination_intensity) -> uint8_t
        {
            return 255 * std::min(std::max(illumination_intensity, 0.f), 1.f);
        };

        // return RGBA() lambda called on red, green and blue channel
        return RGBA{
            get_pixel_color(illumination[0]),
            get_pixel_color(illumination[1]),
            get_pixel_color(illumination[2])};
    };

    // seeding the random number generator so each
    // thread is seeded differently since each thread
    // has a diff start.
    std::mt19937 mt_random_number_generator(start);
    std::uniform_real_distribution<float> shutter_time(0.f, 1.f);

    // Set up for dOF ...Heavily reliant on:
    // https://raytracing.github.io/books/RayTracingInOneWeekend.html#defocusblur
    std::uniform_real_distribution<float> random_neg1_1(-1.f, 1.f);

    const float aperture = camera.getAperture();
    const float focal_length = camera.getFocalLength();
    const glm::mat4 inv_view = camera.getInverseViewMatrix();

    const float defocus_radius = focal_length * std::tan(glm::radians(aperture / 2.f));

    // camera right * radius
    const glm::vec3 defocus_disk_u = glm::vec3(inv_view[0]) * defocus_radius;

    // camera up * radius
    const glm::vec3 defocus_disk_v = glm::vec3(inv_view[1]) * defocus_radius;
    auto random_in_unit_disk = [&]() -> glm::vec2
    {
        while (true)
        {
            glm::vec2 p(random_neg1_1(mt_random_number_generator), random_neg1_1(mt_random_number_generator));
            if (glm::dot(p, p) < 1.f)
                return p;
        }
    };

    const RayDifferentials ray_differentials = camera.getRayDifferentials(m_samples_per_pixel_side);
    // TODO: Implement the ray tracing algorithm. Good luck!
    for (int row = start; row < stop; ++row)
    {
        for (int col = 0; col < scene.width(); ++col)
        {
            glm::vec4 total_color_illumination_within_pixel = glm::vec4(0);

            int sample_sqr = std::pow(m_samples_per_pixel_side, 2);

            // looping from the first sample to the last, sqr since in a grid its side*side...
            for (int sample = 0; sample < sample_sqr; ++sample)
            {
                // Honestly, could've accessed some of this locally, will clean up.

                // For every sample here, let's get the offset within the pixel
                glm::vec2 ray_sample_offset = get_ray_offset_for_pixel(sample,
                                                                       m_samples_per_pixel_side,
                                                                       m_config.superSamplerPattern,
                                                                       mt_random_number_generator);

                // Get the ray for that sample location ...
                Ray ray = camera.getRayInWorldCoordForPixel(row, col, ray_sample_offset);
                ray.time = shutter_time(mt_random_number_generator);

                // Let's modify the ray to simulate depth of field
                if (m_config.enableDepthOfField && aperture > 0.f)
                {
                    glm::vec3 center = glm::vec3(ray.pos);
                    glm::vec3 pixel_sample = center + focal_length * glm::vec3(ray.dir);

                    glm::vec2 p = random_in_unit_disk();

                    glm::vec3 ray_origin = center + p.x * defocus_disk_u + p.y * defocus_disk_v;

                    ray.pos = glm::vec4(ray_origin, 1.f);

                    ray.dir = glm::vec4(pixel_sample - ray_origin, 0.f);
                }

                // Add that ray's color(trace ray) to the total illumination for that pixel...
                total_color_illumination_within_pixel += trace_ray(ray, ray_differentials, 0, scene);
            }

            // Take the average of all cumulated colors to get the pixel's final color.
            glm::vec4 pixel_color_illumination = glm::vec4((glm::vec3)total_color_illumination_within_pixel / (float)sample_sqr, 1);

            int pixel_index = row * scene.width() + col;
            imageData[pixel_index] = toRGBA(pixel_color_illumination);
        }
    }
}

glm::vec2 RayTracer::get_ray_offset_for_pixel(int sample_num, int sample_count, SuperSamplerPattern sample_pattern, std::mt19937 &random_num_generator)
{

    int ray_row_within_pixel = sample_num / sample_count;
    int ray_column_within_pixel = sample_num % sample_count;

    if (sample_pattern == SuperSamplerPattern::Grid)
    {
        // logic you have a grid cell
        // split it into n parts, row wise and col wise
        // then the location would be ray_row_within_pixel/sample_count, ray_column_within_pixel/sample_count.
        // Next, within that split, take the ray to the center so add 0.5 to the row and col
        return glm::vec2((ray_column_within_pixel + 0.5) / sample_count, (ray_row_within_pixel + 0.5) / sample_count);
    }
    else
    {
        // generate random
        std::uniform_real_distribution<float> distribution(0, 1);
        float random_row_offset = distribution(random_num_generator);
        float random_column_offset = distribution(random_num_generator);

        if (sample_pattern == SuperSamplerPattern::Stratified)
        {
            // Collab Grid + random, instead of putting at center
            // of each pixel's division, put at a random location with
            // each pixel's division.
            return glm::vec2((ray_column_within_pixel + random_column_offset) / sample_count, (ray_row_within_pixel + random_row_offset) / sample_count);
        }
        else
        {
            // It's just random so return it
            return glm::vec2(random_column_offset, random_row_offset);
        }
    }
}
