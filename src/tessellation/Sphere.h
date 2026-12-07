#pragma once

#include "tessellation/shape.h"

class Sphere : public Shape
{
public:
    std::vector<float> generate(int param1, int param2) const override;
};
