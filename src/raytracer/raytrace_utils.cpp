#include "raytrace_utils.h"
#include "raytracescene.h"
#include <algorithm>
#include <random>

IncidentLightInfo get_incident_light_info_for(const SceneLightData &light, glm::vec3 hit_point)
{
    glm::vec3 direction{0};
    float distance = 0;
    float attenuation = 0;

    auto get_vanilla_attenuation = [&light](float distance)
    {
        float vanilla_attenuation;
        vanilla_attenuation = 1.f / (light.function[0] + distance * light.function[1] + std::pow(distance, 2) * light.function[2]);
        vanilla_attenuation = std::min(1.f, vanilla_attenuation);

        return vanilla_attenuation;
    };

    // A to B == B - A
    glm::vec3 hit_to_light = glm::vec3(light.pos) - hit_point;

    switch (light.type)
    {
    case LightType::LIGHT_DIRECTIONAL:
        direction = -glm::normalize(glm::vec3(light.dir));
        distance = std::numeric_limits<float>::infinity();
        attenuation = 1;
        break;
    case LightType::LIGHT_POINT:
        direction = glm::normalize(hit_to_light);
        distance = glm::length(hit_to_light);
        attenuation = get_vanilla_attenuation(distance);
        break;
    case LightType::LIGHT_SPOT:
    {
        direction = glm::normalize(hit_to_light);
        distance = glm::length(hit_to_light);
        // attenuation = vanilla * angular component.
        attenuation = get_vanilla_attenuation(distance);
        // getting attenuation for spot light

        // get direction axis of this spot light
        auto light_direction = glm::normalize(glm::vec3(light.dir));

        // recall direction(L) points from hit point to light, so
        // we flip it to get the right angle ...
        auto cos_x = glm::dot(light_direction, -direction);
        // recall dot(a,b) = cos(x); hence x = acos(dot(a,b))
        // strong assumption that a and b are of unit length...

        // clamp cos k since acos range ins [-1, 1]
        cos_x = glm::clamp(cos_x, -1.0f, 1.0f);

        auto angle_x = glm::acos(cos_x);

        auto outer_angle = light.angle;
        auto inner_angle = outer_angle - light.penumbra;

        // angular spec calculation ...
        if (angle_x <= inner_angle)
        {
            attenuation *= 1;
        }
        else if (angle_x > outer_angle)
        {
            attenuation *= 0;
        }
        else
        {
            // it must be in between use falloff model
            auto t = (angle_x - inner_angle) / (outer_angle - inner_angle);
            auto falloff_x = (-2 * std::pow(t, 3)) + (3 * std::pow(t, 2));
            attenuation *= (1 - falloff_x);
        }
        break;
    }
    case LightType::LIGHT_AREA:
    {
        // Treated as a point light at the rectangle's center
        // incase if we use an area light without sampling
        glm::vec3 center = glm::vec3(light.pos + 0.5f * light.uvec + 0.5f * light.vvec);
        glm::vec3 to_center = center - hit_point;
        direction = glm::normalize(to_center);
        distance = glm::length(to_center);
        attenuation = get_vanilla_attenuation(distance);
        break;
    }
    }

    return IncidentLightInfo{direction, attenuation, distance};
}

glm::vec3 point_on_light(const SceneLightData &light, int u, int v, bool jitter)
{
    // Preserves the state and keeps one copy per thread rather than a shared
    // across thread copy. Avoid bugs that can result from shared state and parallelization...
    static thread_local std::mt19937 generator(7);
    static thread_local std::uniform_real_distribution<float> random_0_1(0.f, 1.f);

    glm::vec3 corner = glm::vec3(light.pos);

    glm::vec3 uvec_step = glm::vec3(light.uvec) / (float)light.usteps;
    glm::vec3 vvec_step = glm::vec3(light.vvec) / (float)light.vsteps;

    float offset_u = jitter ? random_0_1(generator) : 0.5f;
    float offset_v = jitter ? random_0_1(generator) : 0.5f;

    return corner + uvec_step * ((float)u + offset_u) + vvec_step * ((float)v + offset_v);
}

std::optional<float> intersect_object(const Ray &ray, const ObjectRenderData &object)
{
    // Ray has to be transformed to object space because
    // it's difficult to apply a ray to a transformed object
    // since a transformation could change the shape of an object
    // hence will the implicit eqn useless sphere => ellipsoid ...
    Ray transformed_ray_to_object_space = Ray{object.inverse_ctm * ray.pos, object.inverse_ctm * ray.dir, ray.time};
    return object.shape->intersect(transformed_ray_to_object_space);
}

std::optional<Hit> bvh_traverse(const BVHNode *node,
                                const Ray &ray,
                                const std::vector<ObjectRenderData> &objects,
                                float closest_t)
{

    // Null node, no hit obviously
    if (node == nullptr)
    {
        return std::nullopt;
    }

    // Check if the ray actually intersect's this node's bounding box...
    // also if it intersect's this box at a place(t) farther than what we've found
    // we don't need to even check it.
    std::optional<float> node_box_t = node->bounding_box.get_t_for_ray(ray);
    if (node_box_t == std::nullopt || node_box_t >= closest_t)
    {
        return std::nullopt;
    }

    // Leaf node, are node's that hold actual objects ...
    std::optional<Hit> hit = std::nullopt;
    if (node->is_leaf())
    {
        // it's a leaf and we know it intersect's the bounding box around this
        // object ...
        // So let's check the actual intersection with the object itself.
        // maybe assert that primitive_indices will of size 1 and just
        // check that one ...
        for (const auto &index : node->primitives_indices)
        {

            // Grab the object ...
            const auto &object = objects[index];

            // If the object has a definitive shape ...
            if (object.shape != nullptr)
            {
                // Intersect with the object to get a potential t
                auto object_t = intersect_object(ray, object);

                // If a t is gotten and that t is less than the closest_t we've seen in traversal...
                if (object_t.has_value() && object_t.value() < closest_t)
                {
                    // .. record a hit
                    hit = Hit{object_t.value(), &object};
                    // update the closest t we've seen,
                    closest_t = object_t.value();
                }
            }
        }

        return hit;
    }

    // Recurse to children to find possible better ts
    std::optional<Hit> left_hit = bvh_traverse(node->left.get(), ray, objects, closest_t);

    // Left child found a hit, update closest t accordingly...
    if (left_hit.has_value())
    {
        hit = left_hit;
        closest_t = left_hit.value().t;
    }

    std::optional<Hit> right_hit = bvh_traverse(node->right.get(), ray, objects, closest_t);

    // Right child found a hit, update closest t accordingly...
    if (right_hit.has_value())
    {
        hit = right_hit;
        closest_t = right_hit.value().t;
    }

    return hit;
}

std::optional<Hit> vanilla_linear_object_traverse(const Ray &ray,
                                                  const std::vector<ObjectRenderData> &objects)
{

    std::optional<Hit> hit = std::nullopt;
    for (const auto &object : objects)
    {
        if (object.shape != nullptr)
        {
            std::optional<float> ray_t = intersect_object(ray, object);

            if (ray_t.has_value())
            {
                if (!hit.has_value() || ray_t.value() < hit->t)
                {
                    hit = Hit{ray_t.value(), &object};
                }
            }
        }
    }

    return hit;
}

// ANTI-ALIASING UTILS
std::unique_ptr<Image> downsample_image(const Image *image, float downsample_factor, bool use_gaussian)
{

    // So many steps captured by Lambdas because I like seeing everything in one place
    // But this function is just three lines of code.
    // See downsample_image func body here below ...

    // so if you're input image was of width 9
    // and you're downsampling by 3; expect output
    // to be 3 ... guard so that it's at least 1.
    int output_image_width = std::max(1.f, std::floor(image->width / downsample_factor));
    int output_image_height = std::max(1.f, std::floor(image->height / downsample_factor));

    // from lecture slides: a = m/k
    // a <= scaling ratio, m <= output image size, k <= input image size
    // We just don't do vanilla 1/downsampling factor for edge boundary condition
    // see AntiAliasing 2; Slide 71-79 and lec for stronger intuition.
    float scaling_ratio_for_x = (float)output_image_width / image->width;
    float scaling_ratio_for_y = (float)output_image_height / image->height;

    // Same AntiAliasing 2; Slides 71-79 help us define a back-map
    // function. The idea is that this equation/mapping
    // tells us where to center the filter in source when scaling
    // the input image.
    // It's tricky to wrap head around but essentially we do
    // sort of backward lookup to codify discrete convolution.
    // Type of thing that needs more practice by hand and staring.
    // l(x) = x/a + (1-a)/2a => a == m/k as defined above.
    // Essentially this makes sure that l(-0.5) = -0.5
    // And l(m-.5) = k - 0.5 <= Same egde bounary gimmick...
    auto back_map = [](float pixel_location, float scaling_ratio) -> float
    {
        return (pixel_location / scaling_ratio) + (1 - scaling_ratio) / (2 * scaling_ratio);
    };

    // AntiALisaing II; Slide 81, essentially ...
    // Says this filter would be called a lot, so looking for ways to optimize
    // 1. calculate radius outside of it since we already know scaling ratio already
    // Need stronger intuition for triangle filter in general...
    float radius_for_x = scaling_ratio_for_x < 1 ? 1.0 / scaling_ratio_for_x : 1.0;
    float radius_for_y = scaling_ratio_for_y < 1 ? 1.0 / scaling_ratio_for_y : 1.0;

    if (use_gaussian)
    {
        radius_for_x = 3.f * (0.5f / std::min(scaling_ratio_for_x, 1.f));
        radius_for_y = 3.f * (0.5f / std::min(scaling_ratio_for_y, 1.f));
    }

    auto get_filter_weight = [&use_gaussian](float pixel_offset_from_center, float radius) -> float
    {
        if (use_gaussian)
        {
            if (std::fabs(pixel_offset_from_center) > radius)
            {
                return 0;
            }

            float sigma = radius / 3.f;
            return std::exp(-(pixel_offset_from_center * pixel_offset_from_center) / (2.f * sigma * sigma));
        }

        if ((pixel_offset_from_center < -radius) || (pixel_offset_from_center > radius))
        {
            return 0;
        }
        else
        {
            return (1 - (std::fabs(pixel_offset_from_center) / radius)) / radius;
        }
    };

    // Relevant Material, AntiAliasing II; Slide 83
    // But this is applying the lecture h_prime's k
    // for every k in the passed in image
    // Here: input width x input height => output_width x input_height
    // Rows stay the same, columns shrink
    auto horizontal_convolve1D_with_filter =
        [&back_map,
         &get_filter_weight,
         &output_image_width,
         &scaling_ratio_for_x,
         &radius_for_x](const RGBA *input_data,
                        int input_width,
                        int input_height) -> std::vector<RGBA>
    {
        std::vector<RGBA> output_data(output_image_width * input_height);

        // For each pixel in the output image...
        for (int row = 0; row < input_height; ++row)
        {
            for (int col = 0; col < output_image_width; ++col)
            {
                // This is where h_prime(AntiAliasing II,Slide 83)
                // comes in play ...

                // represent the sum of pixel_value*weight_value;
                // Think about this as for an output value, it's total is
                // weighted sum as described by convolving with a filter.
                double redChannelSum = 0;
                double greenChannelSum = 0;
                double blueChannelSum = 0;

                // will then divide by total weights used in the filter to normalize
                double total_weights = 0;

                // Intuition here will come when you do it by hand
                // But essentially, we get the center by using the back_map helper
                // Then we look radius units left of the center and radius units
                // right of the center
                // using col since horizontal pass downsamples each col in every row
                float center = back_map(col, scaling_ratio_for_x);
                float left = std::ceil(center - radius_for_x);
                float right = std::floor(center + radius_for_x);

                // I love this, but essentially now we're
                // applying the triangle filter weights to the source pixel's values
                // essentially convolving...
                // Beautiful. this is in 1D btw
                for (int i = left; i <= right; ++i)
                {
                    // Only do this if i is within bounds of the
                    // input image
                    if ((i >= 0) && (i < input_width))
                    {

                        // Get the filter weight
                        double filter_weight_at_i = get_filter_weight(/*offset_from_center=*/i - center, radius_for_x);

                        // Accumulate the sum by multiplying the filter weight by the value at that index
                        redChannelSum += (filter_weight_at_i * (input_data[row * input_width + i].r / 255.0));
                        greenChannelSum += (filter_weight_at_i * (input_data[row * input_width + i].g / 255.0));
                        blueChannelSum += (filter_weight_at_i * (input_data[row * input_width + i].b / 255.0));

                        // Add to the total weight for normalization purposes
                        total_weights += filter_weight_at_i;
                    }
                }

                redChannelSum /= total_weights;
                greenChannelSum /= total_weights;
                blueChannelSum /= total_weights;

                output_data[row * output_image_width + col] = RGBA{(std::uint8_t)std::round(redChannelSum * 255),
                                                                   (std::uint8_t)std::round(greenChannelSum * 255),
                                                                   (std::uint8_t)std::round(blueChannelSum * 255)};
            }
        }

        return output_data;
    };

    // Honestly, I know it's a lot of repeated code from horizontal
    // Tricky to have just 1 function for it, I tried to generalize use
    // some stride inputs param but I'm be trading less lines of code
    // for less clarity on what is actually going on. So I'll go for the dupe.
    // Here: input width x input height => input_width x output_height
    // Cols stay the same, rows shrink
    auto vertical_convolve1D_with_filter =
        [&back_map,
         &get_filter_weight,
         &output_image_height,
         &scaling_ratio_for_y,
         &radius_for_y](const RGBA *input_data,
                        int input_width,
                        int input_height) -> std::vector<RGBA>
    {
        std::vector<RGBA> output_data(input_width * output_image_height);

        // For each pixel in the output image...
        for (int row = 0; row < output_image_height; ++row)
        {
            for (int col = 0; col < input_width; ++col)
            {
                // This is where h_prime(AntiAliasing II,Slide 83)
                // comes in play ...

                // represent the sum of pixel_value*weight_value;
                // Think about this as for an output value, it's total is
                // weighted sum as described by convolving with a filter.
                double redChannelSum = 0;
                double greenChannelSum = 0;
                double blueChannelSum = 0;

                // will then divide by total weights used in the filter to normalize
                double total_weights = 0;

                // Intuition here will come when you do it by hand
                // But essentially, we get the center by using the back_map helper
                // Then we look radius units left of the center and radius units
                // right of the center
                // using row since vertical pass downsamples each col in every row
                float center = back_map(row, scaling_ratio_for_y);
                float left = std::ceil(center - radius_for_y);
                float right = std::floor(center + radius_for_y);

                // I love this, but essentially now we're
                // applying the triangle filter weights to the source pixel's values
                // essentially convolving...
                // Beautiful. this is in 1D btw
                for (int i = left; i <= right; ++i)
                {
                    // Only do this if i is within bounds of the
                    // input image
                    if ((i >= 0) && (i < input_height))
                    {

                        // Get the filter weight
                        double filter_weight_at_i = get_filter_weight(/*offset_from_center=*/i - center, radius_for_y);

                        // Accumulate the sum by multiplying the filter weight by the value at that index
                        redChannelSum += (filter_weight_at_i * (input_data[i * input_width + col].r / 255.0));
                        greenChannelSum += (filter_weight_at_i * (input_data[i * input_width + col].g / 255.0));
                        blueChannelSum += (filter_weight_at_i * (input_data[i * input_width + col].b / 255.0));

                        // Add to the total weight for normalization purposes
                        total_weights += filter_weight_at_i;
                    }
                }

                redChannelSum /= total_weights;
                greenChannelSum /= total_weights;
                blueChannelSum /= total_weights;

                output_data[row * input_width + col] = RGBA{(std::uint8_t)std::round(redChannelSum * 255),
                                                            (std::uint8_t)std::round(greenChannelSum * 255),
                                                            (std::uint8_t)std::round(blueChannelSum * 255)};
            }
        }

        return output_data;
    };

    // ALL LAMBDAS DONE ...
    // Downsample_image func body here below ...
    // Call horizontal Pass first; then vertical pass
    // CHECK to ensure, it doesn't matter which u call first
    std::vector<RGBA> downsample_output_data = horizontal_convolve1D_with_filter(image->data,
                                                                                 image->width,
                                                                                 image->height);

    downsample_output_data = vertical_convolve1D_with_filter(downsample_output_data.data(),
                                                             output_image_width,
                                                             image->height);

    RGBA *image_data = new RGBA[output_image_width * output_image_height];
    std::copy(downsample_output_data.begin(), downsample_output_data.end(), image_data);

    return std::make_unique<Image>(Image{image_data, output_image_width, output_image_height});
}