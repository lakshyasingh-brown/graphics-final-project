#pragma once

#include "utils/rgba.h"
#include <QString>
#include <QImage>
#include <iostream>

struct Image {
    std::vector<RGBA> data;
    int width;
    int height;
};

std::optional<Image> loadImageFromFile(std::string file);
