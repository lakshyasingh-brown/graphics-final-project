#include "utils/rgba.h"
#include <vector>

inline float box_g (float x, float a){
    auto radius = 1/a;
    if(std::fabs(x) < radius)
        return 1.f;
    else
        return 0.f;
}

std::vector<RGBA> horizontalBoxPass(const std::vector<RGBA>& input, int width, int height) {
    const float SCALE = 1.f / 2.f;
    const float a = SCALE;
    int newWidth = width * SCALE;
    std::vector<RGBA> output(newWidth * height);

    // Task 11a: Implement horizontal pass of the box filter
    // Apply the kernel horizontally, downsampling width by 2
    for (int r = 0; r < height; r++){
        for (int k = 0; k < newWidth; k++){
            float center = k / a + (1.f - a) / (2.f * a);
            int left = std::ceil(center - 1/a);
            int right = std::floor(center + 1/a);
            float redAcc = 0.f;
            float greenAcc = 0.f;
            float blueAcc = 0.f;
            float weightsAcc = 0.f;
            for(int i = left; i <= right; i++){
                if(i < 0 || i > width - 1)
                    continue;
                auto w = box_g(i-center, a);
                const auto& pixel = input[r*width + i];
                redAcc +=  w * pixel.r;
                greenAcc +=  w * pixel.g;
                blueAcc +=  w * pixel.b;
                weightsAcc += w;
            }
            redAcc = redAcc / weightsAcc;
            greenAcc = greenAcc / weightsAcc;
            blueAcc = blueAcc / weightsAcc;
            output[r*newWidth+k] = RGBA{static_cast<uint8_t>(round((std::clamp(redAcc/255.f, 0.f, 1.f))*255.f)),
                                            static_cast<uint8_t>(round((std::clamp(greenAcc/255.f, 0.f, 1.f))*255.f)),
                                            static_cast<uint8_t>(round((std::clamp(blueAcc/255.f, 0.f, 1.f))*255.f)),
                                            255} ;
        }
    }

    return output;
}

std::vector<RGBA> verticalBoxPass(const std::vector<RGBA>& input, int width, int height) {
    const float SCALE = 1.f / 2.f;
    const float a = SCALE;
    int newHeight = height * SCALE;
    std::vector<RGBA> output(width * newHeight);

    // Task 11b: Implement vertical pass of the box filter
    // Apply the kernel vertically, downsampling height by 2

    for (int k = 0; k < newHeight; k++){
        for (int c = 0; c < width; c++){
            float center = k / a + (1.f - a) / (2.f * a);
            int left = std::ceil(center - 1/a);
            int right = std::floor(center + 1/a);
            float redAcc = 0.f;
            float greenAcc = 0.f;
            float blueAcc = 0.f;
            float weightsAcc = 0.f;
            for(int i = left; i <= right; i++){
                if(i < 0 || i > height - 1)
                    continue;
                auto w = box_g(i-center, a);
                const auto& pixel = input[i*width + c];
                redAcc +=  w * pixel.r;
                greenAcc +=  w * pixel.g;
                blueAcc +=  w * pixel.b;
                weightsAcc += w;
            }
            redAcc = redAcc / weightsAcc;
            greenAcc = greenAcc / weightsAcc;
            blueAcc = blueAcc / weightsAcc;
            output[k*width+c] = RGBA{static_cast<uint8_t>(round((std::clamp(redAcc/255.f, 0.f, 1.f))*255.f)),
                                         static_cast<uint8_t>(round((std::clamp(greenAcc/255.f, 0.f, 1.f))*255.f)),
                                         static_cast<uint8_t>(round((std::clamp(blueAcc/255.f, 0.f, 1.f))*255.f)),
                                         255} ;
        }
    }

    return output;
}