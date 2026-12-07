#ifndef MIPMAP_H
#define MIPMAP_H

#include "utils/imagereader.h"
#include <vector>



std::vector<Image> generateMipmapChain(const Image image);

#endif // MIPMAP_H
