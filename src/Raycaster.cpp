#include "bvh/Raycaster.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#define TINYBVH_IMPLEMENTATION
#include <tiny_bvh.h>

namespace bvh {

class Raycaster::Impl {
public:
    explicit Impl(const Mesh& source) : mesh(source) {
        if (mesh.indices.empty() || mesh.indices.size() % 3 != 0) {
            throw std::invalid_argument("Mesh must contain complete triangles");
        }

        triangles.reserve(mesh.indices.size());
        for (const std::uint32_t index : mesh.indices) {
            if (index >= mesh.vertices.size()) {
                throw std::invalid_argument("Mesh index is outside the vertex array");
            }
            const Eigen::Vector3f& vertex = mesh.vertices[index];
            triangles.emplace_back(vertex.x(), vertex.y(), vertex.z(), 0.0f);
        }
        acceleration.Build(triangles.data(), static_cast<std::uint32_t>(mesh.triangleCount()));
    }

    Mesh mesh;
    std::vector<tinybvh::bvhvec4> triangles;
    tinybvh::BVH acceleration;
};

Raycaster::Raycaster(const Mesh& mesh) : impl_(std::make_unique<Impl>(mesh)) {}
Raycaster::~Raycaster() = default;
Raycaster::Raycaster(Raycaster&&) noexcept = default;
Raycaster& Raycaster::operator=(Raycaster&&) noexcept = default;

std::optional<Hit> Raycaster::cast(const Ray& query) const {
    const float directionLength = query.direction.norm();
    if (!std::isfinite(directionLength) || directionLength <= std::numeric_limits<float>::epsilon()) {
        throw std::invalid_argument("Ray direction must be finite and non-zero");
    }
    if (!query.origin.allFinite() || query.minDistance < 0.0f || query.maxDistance < query.minDistance) {
        throw std::invalid_argument("Ray origin or distance range is invalid");
    }

    const Eigen::Vector3f direction = query.direction / directionLength;
    const Eigen::Vector3f traceOrigin = query.origin + direction * query.minDistance;
    const float traceMaxDistance = query.maxDistance - query.minDistance;
    tinybvh::Ray ray(
        tinybvh::bvhvec3(traceOrigin.x(), traceOrigin.y(), traceOrigin.z()),
        tinybvh::bvhvec3(direction.x(), direction.y(), direction.z()),
        traceMaxDistance);
    impl_->acceleration.Intersect(ray);

    if (ray.hit.t >= traceMaxDistance) {
        return std::nullopt;
    }

    const std::uint32_t triangleId = ray.hit.prim;
    const std::size_t offset = static_cast<std::size_t>(triangleId) * 3;
    if (offset + 2 >= impl_->mesh.indices.size()) {
        throw std::runtime_error("BVH returned an invalid triangle id");
    }

    const Eigen::Vector3f& a = impl_->mesh.vertices[impl_->mesh.indices[offset]];
    const Eigen::Vector3f& b = impl_->mesh.vertices[impl_->mesh.indices[offset + 1]];
    const Eigen::Vector3f& c = impl_->mesh.vertices[impl_->mesh.indices[offset + 2]];
    const Eigen::Vector3f cross = (b - a).cross(c - a);
    const float crossLength = cross.norm();

    Hit result;
    result.distance = ray.hit.t + query.minDistance;
    result.position = query.origin + direction * result.distance;
    if (crossLength > std::numeric_limits<float>::epsilon()) {
        result.normal = cross / crossLength;
    } else {
        result.normal = Eigen::Vector3f::Zero();
    }
    result.barycentric = Eigen::Vector3f(1.0f - ray.hit.u - ray.hit.v, ray.hit.u, ray.hit.v);
    result.triangleId = triangleId;
    return result;
}

std::vector<BvhNodeBounds> Raycaster::debugBvhBounds() const {
    std::vector<BvhNodeBounds> result;
    result.reserve(static_cast<std::size_t>(impl_->acceleration.NodeCount()));

    struct PendingNode {
        std::uint32_t index;
        std::uint32_t depth;
    };
    std::vector<PendingNode> pending{{0, 0}};
    while (!pending.empty()) {
        const PendingNode current = pending.back();
        pending.pop_back();

        const tinybvh::BVH::BVHNode& node = impl_->acceleration.bvhNode[current.index];
        result.push_back({
            Eigen::Vector3f(node.aabbMin.x, node.aabbMin.y, node.aabbMin.z),
            Eigen::Vector3f(node.aabbMax.x, node.aabbMax.y, node.aabbMax.z),
            current.depth,
            node.triCount,
        });

        if (!node.isLeaf()) {
            pending.push_back({node.leftFirst + 1, current.depth + 1});
            pending.push_back({node.leftFirst, current.depth + 1});
        }
    }
    return result;
}

} // namespace bvh
