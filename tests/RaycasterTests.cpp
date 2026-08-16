#include <cmath>
#include <iostream>

#include "bvh/Raycaster.hpp"

namespace {

bool near(float left, float right, float tolerance = 1.0e-5f) {
    return std::abs(left - right) <= tolerance;
}

} // namespace

int main() {
    const bvh::Mesh mesh{
        {
            Eigen::Vector3f(-1.0f, -1.0f, 0.0f),
            Eigen::Vector3f(1.0f, -1.0f, 0.0f),
            Eigen::Vector3f(0.0f, 1.0f, 0.0f),
            Eigen::Vector3f(-1.0f, -1.0f, 2.0f),
            Eigen::Vector3f(1.0f, -1.0f, 2.0f),
            Eigen::Vector3f(0.0f, 1.0f, 2.0f),
        },
        {0, 1, 2, 3, 4, 5},
    };
    const bvh::Raycaster raycaster(mesh);

    const std::vector<bvh::BvhNodeBounds> bounds = raycaster.debugBvhBounds();
    if (bounds.empty() || bounds.front().minimum.x() > -1.0f || bounds.front().maximum.z() < 2.0f) {
        std::cerr << "Expected the BVH root bounds to contain the mesh\n";
        return 1;
    }

    const auto hit = raycaster.cast({
        Eigen::Vector3f(0.0f, 0.0f, -2.0f),
        Eigen::Vector3f(0.0f, 0.0f, 4.0f),
    });
    if (!hit || !near(hit->distance, 2.0f) || !near(hit->position.z(), 0.0f)
        || hit->triangleId != 0) {
        std::cerr << "Expected a hit at distance 2 on triangle 0\n";
        return 1;
    }

    const auto miss = raycaster.cast({
        Eigen::Vector3f(2.0f, 2.0f, -2.0f),
        Eigen::Vector3f(0.0f, 0.0f, 1.0f),
    });
    if (miss) {
        std::cerr << "Expected ray to miss\n";
        return 1;
    }

    const auto rangedHit = raycaster.cast({
        Eigen::Vector3f(0.0f, 0.0f, -2.0f),
        Eigen::Vector3f(0.0f, 0.0f, 1.0f),
        2.5f,
        10.0f,
    });
    if (!rangedHit || !near(rangedHit->distance, 4.0f) || rangedHit->triangleId != 1) {
        std::cerr << "Expected the range-clipped ray to hit triangle 1 at distance 4\n";
        return 1;
    }

    return 0;
}
