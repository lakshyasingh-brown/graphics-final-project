#include "filterutils.h"
#include "utils/rgba.h"
#include <algorithm>
#include <cstring>
#include <cstdint>
#include <cstdlib>
#include <cmath>
#include <vector>

namespace FilterUtils {

inline std::uint8_t floatToUint8(float x) {
    return round(x * 255.f);
}

// getPixelRepeated(), getPixelReflected(), and getPixelWrapped() all
// have the same input arguments:
//
// data   - the image's data
// width  - the image's width
// height - the image's height
// x      - the x coordinate of the pixel you're attempting to access
// y      - the y coordinate of the pixel you're attempting to access

// Repeats the pixel on the edge of the image such that A,B,C,D looks like ...A,A,A,B,C,D,D,D...
RGBA getPixelRepeated(std::vector<RGBA> &data, int width, int height, int x, int y) {
    int newX = (x < 0) ? 0 : std::min(x, width  - 1);
    int newY = (y < 0) ? 0 : std::min(y, height - 1);
    return data[width * newY + newX];
}

// Flips the edge of the image such that A,B,C,D looks like ...C,B,A,B,C,D,C,B...
RGBA getPixelReflected(std::vector<RGBA> &data, int width, int height, int x, int y) {
    // Task 5: implement this function
    int newX = x < 0 ? - x : ((x > width - 1) ? (width - 1) - (x - (width - 1)) :x);
    int newY = y < 0 ? - y : ((y > height - 1) ? (height - 1) - (y - (height - 1)) :y);

    return data[width * newY + newX];
}

// Wraps the image such that A,B,C,D looks like ...C,D,A,B,C,D,A,B...
RGBA getPixelWrapped(std::vector<RGBA> &data, int width, int height, int x, int y) {
    int newX = (x < 0) ? x + width  : x % width;
    int newY = (y < 0) ? y + height : y % height;
    return data[width * newY + newX];
}

// Assumes the input kernel is square, and has an odd-numbered side length
void convolve2D(std::vector<RGBA> &data, int width, int height, const std::vector<float> &kernel) {
    // Task 2: initialize a vector, called `result`, to temporarily store your output image data
    std::vector<RGBA> result;
    result.assign(width * height, {0,0,0,255});

    // Task 3: obtain the kernel's dimensions
    int side_length = std::sqrt(kernel.size());

    for (int r = 0; r < height; r++) {
        for (int c = 0; c < width; c++) {
            size_t centerIndex = r * width + c;

            // Task 4:
            // 1. Initialize redAcc, greenAcc, and blueAcc float variables
            // 2. Iterate over the kernel using its dimensions from Task 3.
            //    - Get the value, called `weight`, of the kernel at some position.
            //      - Remember that we're doing convolution, so we must "flip" the
            //        given kernel. How can you do that through (clever) indexing?
            //    - Get the value, called `pixel`, of the corresponding pixel in the canvas.
            // 3. Accumulate `weight * pixel` for each channel in redAcc, greenAcc, and blueAcc accordingly
            float redAcc = 0.f;
            float greenAcc = 0.f;
            float blueAcc = 0.f;
            for(int k_r = 0; k_r<side_length; k_r++){
                for (int k_c = 0; k_c < side_length ; k_c++){
                    int y = r + (k_r-side_length/2);
                    int x = c + (k_c-side_length/2);
                    int kernel_index = (side_length - 1 - k_r) * side_length + (side_length - 1 - k_c);
                    float weight = kernel[kernel_index];
                    RGBA pixel_val = getPixelReflected(data, width, height, x, y);
                    redAcc += (float)pixel_val.r  * weight;
                    greenAcc += (float)pixel_val.g * weight;
                    blueAcc += (float)pixel_val.b * weight;
                }
            }

            // Task 6: Update buffer with the new RGBA pixel value created from
            //          redAcc, greenAcc, and blueAcc

            result[centerIndex] = RGBA{floatToUint8(std::clamp(redAcc/255.f, 0.f, 1.f)),
                                       floatToUint8(std::clamp(greenAcc/255.f, 0.f, 1.f)),
                                       floatToUint8(std::clamp(blueAcc/255.f, 0.f, 1.f)),
                                       255} ;
        }

    }

    // Task 7: Copy the RGBA data from `result` (Task 2) to `data`
    for(int i =0; i < result.size(); i++)
        data[i] = result[i];
}

}
