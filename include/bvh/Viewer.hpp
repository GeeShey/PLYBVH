#pragma once

#include <optional>

#include "bvh/Mesh.hpp"
#include "bvh/Raycaster.hpp"

namespace bvh {

void showDebugView(
    const Mesh& mesh,
    const Raycaster& raycaster,
    const Ray& ray,
    const std::optional<Hit>& hit);

} // namespace bvh
