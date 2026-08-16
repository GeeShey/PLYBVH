#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Core>

namespace bvh {

struct Mesh {
    std::vector<Eigen::Vector3f> vertices;
    std::vector<std::uint32_t> indices;

    [[nodiscard]] std::size_t triangleCount() const noexcept {
        return indices.size() / 3;
    }
};

} // namespace bvh
