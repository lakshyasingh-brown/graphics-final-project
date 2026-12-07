#include "utils/imagereader.h"
#include "utils/rgba.h"
#include <QString>
#include <QPainter>
#include <QImage>
#include <QDir>
#include <QFileInfo>
#include <vector>


inline float triangle_g (float x, float a){
    auto radius = 1/a;
    if(std::fabs(x) < radius)
        return (1-std::fabs(x)*a)*a;
    else
        return 0.f;
}

Image horizontalTrianglePass(const Image& input, int factor) {
    const float SCALE = 1.f /factor;
    const float a = SCALE;
    int newWidth = input.width * SCALE;
    std::vector<RGBA> data(newWidth * input.height);

    for (int r = 0; r < input.height; r++){
        for (int k = 0; k < newWidth; k++){
            float center = k / a + (1.f - a) / (2.f * a);
            int left = std::ceil(center - 1/a);
            int right = std::floor(center + 1/a);
            float redAcc = 0.f;
            float greenAcc = 0.f;
            float blueAcc = 0.f;
            float weightsAcc = 0.f;
            for(int i = left; i <= right; i++){
                if(i < 0 || i > input.width - 1)
                    continue;
                auto w = triangle_g(i-center, a);
                const auto& pixel = input.data[r*input.width + i];
                redAcc +=  w * pixel.r;
                greenAcc +=  w * pixel.g;
                blueAcc +=  w * pixel.b;
                weightsAcc += w;
            }
            redAcc = redAcc / weightsAcc;
            greenAcc = greenAcc / weightsAcc;
            blueAcc = blueAcc / weightsAcc;
            data[r*newWidth+k] = RGBA{static_cast<uint8_t>(round((std::clamp(redAcc/255.f, 0.f, 1.f))*255.f)),
                                            static_cast<uint8_t>(round((std::clamp(greenAcc/255.f, 0.f, 1.f))*255.f)),
                                            static_cast<uint8_t>(round((std::clamp(blueAcc/255.f, 0.f, 1.f))*255.f)),
                                            255} ;
        }
    }


    return Image{data,newWidth, input.height};
}

Image verticalTrianglePass(const Image& input, int factor) {
    const float SCALE = 1.f /factor;
    const float a = SCALE;
    int newHeight = input.height * SCALE;
    std::vector<RGBA> data(input.width * newHeight);
    Image output = {data, input.width, newHeight};

    // Task 11b: Implement vertical pass of the box filter
    // Apply the kernel vertically, downsampling height by 2

    for (int k = 0; k < newHeight; k++){
        for (int c = 0; c < input.width; c++){
            float center = k / a + (1.f - a) / (2.f * a);
            int left = std::ceil(center - 1/a);
            int right = std::floor(center + 1/a);
            float redAcc = 0.f;
            float greenAcc = 0.f;
            float blueAcc = 0.f;
            float weightsAcc = 0.f;
            for(int i = left; i <= right; i++){
                if(i < 0 || i > input.height - 1)
                    continue;
                auto w = triangle_g(i-center, a);
                const auto& pixel = input.data[i*input.width + c];
                redAcc +=  w * pixel.r;
                greenAcc +=  w * pixel.g;
                blueAcc +=  w * pixel.b;
                weightsAcc += w;
            }
            redAcc = redAcc / weightsAcc;
            greenAcc = greenAcc / weightsAcc;
            blueAcc = blueAcc / weightsAcc;
            output.data[k*input.width+c] = RGBA{static_cast<uint8_t>(round((std::clamp(redAcc/255.f, 0.f, 1.f))*255.f)),
                                         static_cast<uint8_t>(round((std::clamp(greenAcc/255.f, 0.f, 1.f))*255.f)),
                                         static_cast<uint8_t>(round((std::clamp(blueAcc/255.f, 0.f, 1.f))*255.f)),
                                         255} ;
        }
    }

    return output;
}

Image downsampleByFactor(const Image input, int factor) {
    Image output = verticalTrianglePass(horizontalTrianglePass(input, factor), factor);
    return output;
}

std::vector<Image> generateMipmapChain(const Image original) {
    // Task 12: Generate a complete mipmap chain
    // Create multiple mipmap levels by repeatedly calling downsampleBy2
    // Each level should be half the dimensions of the previous level
    // Continue until width or height reaches 1
    std::vector<Image> mipmapChain;
    mipmapChain.push_back(original);
    int currWidth = original.width;
    int currHeight = original.height;
    int factor = 2;
    while(currWidth > 1  && currHeight > 1){
        mipmapChain.push_back(downsampleByFactor(original,factor));
        currWidth /= 2;
        currHeight /= 2;
        factor *= 2;
    }

    return mipmapChain;
}