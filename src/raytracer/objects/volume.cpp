#include "volume.h"
#include <algorithm>
#include <glm/gtc/constants.hpp>
#include <random>
#include <glm/gtc/noise.hpp>
#include "raytracer/raytrace_utils.h"

Volume::Volume() {}

// returns a float [0, 1)
float random_0_1()
{
    // Preserves the state and keeps one copy per thread rather than a shared
    // across thread copy. Avoid bugs that can result from shared state and parallelization...
    static thread_local std::mt19937 generator(1);
    static thread_local std::uniform_real_distribution<float> distribution(0.f, 1.f);

    return distribution(generator);
}

bool Volume::intersectRange(const Ray &world_ray, float &t0, float &t1) const
{

    if (!shape)
    {
        return false;
    }

    // Transform Ray to object space ...
    Ray object_space_ray = Ray{inverse_ctm * world_ray.pos, inverse_ctm * world_ray.dir};

    // Get the t0 and t1 for this volumne's shape ...
    return shape->intersect_range(object_space_ray, t0, t1);
}

glm::vec4 Volume::shade(const Ray &world_ray,
                        float t0, float t1,
                        glm::vec4 background_color,
                        const std::vector<SceneLightData> &lights) const
{
    glm::vec3 normalized_ray_dir = glm::normalize(world_ray.dir);

    // Converting t's to actual physical distances and not just points...
    // Useful for marching and BEER
    t0 *= glm::length(world_ray.dir);
    t1 *= glm::length(world_ray.dir);

    float distance = t1 - t0;

    if (distance <= 0)
    {
        return background_color;
    }

    // It's not just absorption that takes away
    // the power of light, out scattering too.
    // So let's capture that in an extinction var.
    // Captures the potential of light to be dimmed.
    // So instead if using just absorption, we'd use
    // the extinction param.
    float sigma_t = sigma_a + sigma_s;

    // Get the number of steps from the target step size ...
    int num_of_steps = std::min(MAX_STEPS, (int)std::ceil(distance / target_step_size_));

    // Get the actual step size that will ensure no gaps.
    float actual_step_size = distance / num_of_steps;

    // Beer's Law Babyyy...
    // Amount of light that passes throgh a volume reduces with a higher distance
    // and higher absorption coeff(absorption coeff: probability of particles absorping over some distance).
    // Also another way to see it, as particles increase, the opacity increases due to absorption;
    // hence less light goes through. This is Key.
    // float transmission = glm::exp(-distance * sigma_a);

    // 1 - transmission now represent's volume's opacity
    // glm::vec3 background_color_through_vol = (transmission * glm::vec3(background_color)) +
    //                                          ((1 - transmission) * glm::vec3(scatter));

    // Start transmission as 1, we'll reduce as we move through
    // the volume.
    float transmission = 1;

    // Start the vol color as black, we'll accumulate as we move through
    // the volume.
    glm::vec3 volume_color{0};

    // Typically, we Locatee the sample at the middle of the segment
    float sample_position_within_step = 0.5;

    // However, we jitter to avoid banding since midpoints samples sit
    // kind of at the same location as neighbors so bands can occur
    // we jitter to trade bands for noise.
    // Jitter === Randomly step
    if (jitter)
    {
        sample_position_within_step = random_0_1();
    }

    // Now let's march forward starting with from t0 -> t1.
    for (int step = 0; step < num_of_steps; ++step)
    {
        // March to this step's t ...

        float step_t = t0 + actual_step_size * (step + sample_position_within_step);

        // Just get the sample location using the calculated t and
        // ray = p + td
        glm::vec3 step_sample_pos = glm::vec3(world_ray.pos) + step_t * normalized_ray_dir;

        // Get the density for this sample
        float sample_density = density(step_sample_pos);

        // As you march forward each sample is subject to beer
        // transmission is determined by distance and absorption coeff
        // Scaled by the sample's density
        float sample_transmission = glm::exp(-actual_step_size * sigma_t * sample_density);

        // Only scatter when there are particles, i.e. there's some density
        // in this sample
        if (sample_density > 0)
        {
            // Density also affects the scatter light ray and its contribution
            // to the volume color. Main idea: ray march from sample to light ray
            // to account for varying densities across the medium ...
            for (const auto &light : lights)
            {
                // TODO(oSamDavis): This can most def be a helper
                auto sample_to_light_info = get_incident_light_info_for(light, step_sample_pos);

                // If attenuation of this light to this sample is so low,
                // please skip it
                if (sample_to_light_info.attenuation == 0)
                {
                    continue;
                }

                // Get the direction from this sample to light ...
                glm::vec3 sample_to_light = sample_to_light_info.direction;

                // dot prod geometrically represents how much one vector
                // points in the direction of another ... so we wanna capture
                // how close the view direction lines up with the sample to light
                // direction. Both vectors are unit vectors so it's valid
                float cos_theta = glm::dot(normalized_ray_dir, sample_to_light);

                // Build the light ray based of this light
                Ray light_ray = Ray{glm::vec4(step_sample_pos, 1),
                                    glm::vec4(sample_to_light, 0)};

                // Find the distance btwn the light and this sample
                float light_t0;
                float light_t1;

                // We shall march this range to account for varying densities from sample
                // to light ...
                if (intersectRange(light_ray, light_t0, light_t1))
                {
                    // Get the number of steps from the target step size ...

                    // Normally we'd march till light_t1, but because a light itself could
                    // be inside a volume, let's only march the min distance btwn light_t1
                    // and where the light is located.
                    // light_t1 btw == where light ray leaves volume
                    float march_end = std::min(light_t1, sample_to_light_info.distance);

                    // light is at sample point, perhaps??
                    // please move on
                    if (march_end == 0)
                    {
                        continue;
                    }

                    int num_of_steps_for_light = std::min(MAX_STEPS, (int)std::ceil(march_end / target_light_step_size_));

                    // Get the actual stride that will ensure no gaps.
                    float light_march_stride = march_end / num_of_steps_for_light;

                    // optical depth: used to collect varying
                    // densities across the light ray
                    float tau = 0;
                    // marching loop for light
                    for (int light_step = 0; light_step < num_of_steps_for_light; ++light_step)
                    {
                        // literally march to various sample positions
                        glm::vec3 light_step_pos = step_sample_pos + (float)(light_march_stride * (light_step + 0.5)) * sample_to_light;
                        tau += density(light_step_pos);
                    }

                    // Light gets attenuated as it travels through this volume
                    // Also governed via Beer's Law
                    // Also note that, t0 is 0 since it's inside the volume
                    // so our distance is just t1
                    // Also scale this attenuation by tau which simulates varying densities
                    // in the medium through the sample to light ray ...
                    // sum of densities along this path
                    // TODO(oSamDavis): How does shadows affect this??
                    float light_attenuation = glm::exp(-tau * sigma_t * light_march_stride);

                    // The light from the sample to the eye is attenuated/reduced
                    // half a step since the sample location is x @ the middle of
                    // the sample ... Scaled by the sample's density
                    float half_step_transmission = exp(-actual_step_size * 0.5 * sigma_t * sample_density);

                    // So the sample's light contribution is
                    // The attenuation * half the attenuation * the light's color
                    // L[i]
                    // also let the ray's original vanilla attenuation play a role here
                    glm::vec3 sample_light_contribution = light_attenuation * half_step_transmission * sample_to_light_info.attenuation * glm::vec3(light.color);

                    // Because light can scatter in many directions, we're
                    // interested in the amount that scatters in the direction of
                    // eye so we attenuate the sample_light_contribution by this factor.
                    // in scatterring attenuation... Scaled by the sample's density
                    sample_light_contribution *= sigma_s * sample_density * phase(g, cos_theta);

                    // DOn't forget to multiply by dx since we're integrating
                    // L[i] * dx baby
                    sample_light_contribution *= actual_step_size;

                    // Now we finall accumulate the color based on this light's contribution
                    // to the overall volume color
                    volume_color += transmission * sample_light_contribution;
                }
            }
        }

        // Accumulate the transmission...
        transmission *= sample_transmission;

        // Advantage of forward marching, we can stop marching
        // if we notice the attenuation is too low ...
        // That is, if it's too dim either way we don't even want
        // more samples.
        if (transmission < LOWEST_ATTENUATION)
        {
            // Some russian roullete trick:
            // We kill the photon D-1 times, but the 1 time it survives
            // We allow it survive D times stronger
            // Just mereley breaking, drops some left over light no matter
            // how small or tiny
            if (random_0_1() > (1.f / D))
            {
                break;
            }
            else
            {
                transmission *= D;
            }
        }
    }

    // Combine the background color with the volume's color that we've accumulated
    // Note we accumulated two things from forward marching:
    // (1) Overall transmission which we will use to dim the background color
    // (2) Volume color which we will say is scatter techincally: Might rename
    glm::vec3 final_color = transmission * glm::vec3(background_color) + volume_color;
    return glm::vec4(final_color, 1);
}

float Volume::phase(float g, float cos_theta)
{
    // 1. Isotropic Phase Func: Spreads light Uniformly ...
    // return 1 / (4.f * glm::pi<float>());

    // 2. Anisotropic as defined by Henyey-Greenstein
    // When g = 0; this gives isotropic
    float g_sqr = std::pow(g, 2);
    float denom_term = (1 + g_sqr - (2 * g * cos_theta));
    denom_term = std::pow(denom_term, 1.5);
    return (1.0f - g_sqr) / (4 * glm::pi<float>() * denom_term);
}

float Volume::density(glm::vec3 world_point) const
{
    glm::vec3 object_space_point = inverse_ctm * glm::vec4(world_point, 1);

    // Returns [-1, 1]
    glm::vec3 noise_point = object_space_point * procedural_noise_frequency;
    float noise = 0.f;

    // Density Tweak 2: Fractal Brownian Motion fBm / Chaos
    // fractal pattern made out of the sum of noise layers
    // essentially adding noise at finer scales i.e. more
    // detail
    if (use_fbm)
    {
        float fbm_freq = procedural_noise_frequency;
        float fmb_amp = 1;

        for (int i = 0; i < num_octaves; ++i)
        {
            // accumulate noise at finer scales and add gaps sort of ...
            noise += glm::perlin(noise_point) * std::powf(lunarcity, -H_fractal_increments * i);
            noise_point *= lunarcity;
        }
    }
    else
    {
        noise = glm::perlin(noise_point);
    }

    // Density Tweak 1: Smoothstep for falloff around edges
    // Get the distance btwn sample point and center, then
    // smoothen points that correspond to edges
    // This is the normalized distance btw... center at 0, edges at 1
    float distance = std::min(1.f, shape->edge_distance(object_space_point));

    // smooth step essentially smoothens the curve btwn 0.8 - 1.f
    // the smooth edges around edges we want; essentially fading out the volume
    // before we reach the boundaries
    float falloff = 1 - glm::smoothstep(falloff_start, 1.f, distance);

    if (use_fbm)
    {
        // remove negative values
        return std::max(0.f, noise) * (falloff);
    }
    else
    {
        return (1 + noise) * 0.5 * falloff;
    }
}