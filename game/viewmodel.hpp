#pragma once
#include "scene.hpp"
#include <array>

namespace cg {

// Camera local dimensions: X right, Y up, Z forward, in metres.
struct ViewModelPart {
    Shape shape{Shape::Box};
    Material material{Material::Wood};
    Vec3 offset{}, half{.05f,.05f,.05f}, tint{1,1,1};
    Quat rotation{0,0,0,1};
};

std::vector<ViewModelPart> makeViewModel(unsigned seed,bool marker,bool mallet,bool aiming,
                                          float action=0.f,float reload=0.f);
} // namespace cg
