#pragma once

#include "tessellation/shape.h"

class Cylinder : public Shape
{
public:
    std::vector<float> generate(int param1, int param2) const override;
};
