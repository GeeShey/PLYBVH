#pragma once

#include <cstdint>
#include <memory>
#include <optional>

#include <Eigen/Core>

#include "bvh/Mesh.hpp"

namespace bvh {

struct Ray {
    Eigen::Vector3f origin;
    Eigen::Vector3f direction;
    float minDistance = 0.0f;
    float maxDistance = 1.0e30f;
};

struct Hit {
    Eigen::Vector3f position;
    Eigen::Vector3f normal;
    Eigen::Vector3f barycentric;
    float distance = 0.0f;
    std::uint32_t triangleId = 0;
};

class Raycaster {
public:
    explicit Raycaster(const Mesh& mesh);
    ~Raycaster();

    Raycaster(const Raycaster&) = delete;
    Raycaster& operator=(const Raycaster&) = delete;
    Raycaster(Raycaster&&) noexcept;
    Raycaster& operator=(Raycaster&&) noexcept;

    [[nodiscard]] std::optional<Hit> cast(const Ray& ray) const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace bvh

