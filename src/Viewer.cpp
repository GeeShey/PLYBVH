#include "bvh/Viewer.hpp"

#include <array>
#include <vector>

#include <polyscope/curve_network.h>
#include <polyscope/point_cloud.h>
#include <polyscope/polyscope.h>
#include <polyscope/surface_mesh.h>

namespace bvh {

void showDebugView(const Mesh& mesh, const Ray& ray, const std::optional<Hit>& hit) {
    std::vector<std::array<float, 3>> positions;
    positions.reserve(mesh.vertices.size());
    for (const Eigen::Vector3f& vertex : mesh.vertices) {
        positions.push_back({vertex.x(), vertex.y(), vertex.z()});
    }

    std::vector<std::array<std::uint32_t, 3>> faces;
    faces.reserve(mesh.triangleCount());
    for (std::size_t i = 0; i < mesh.indices.size(); i += 3) {
        faces.push_back({mesh.indices[i], mesh.indices[i + 1], mesh.indices[i + 2]});
    }

    const Eigen::Vector3f direction = ray.direction.normalized();
    const Eigen::Vector3f end = hit ? hit->position : ray.origin + direction;
    std::vector<std::array<float, 3>> rayNodes{
        {ray.origin.x(), ray.origin.y(), ray.origin.z()},
        {end.x(), end.y(), end.z()},
    };
    const std::vector<std::array<std::uint32_t, 2>> rayEdges{{0, 1}};

    polyscope::init();
    polyscope::registerSurfaceMesh("site", positions, faces);
    polyscope::registerCurveNetwork("ray", rayNodes, rayEdges)->setRadius(0.003);
    const std::vector<std::array<float, 3>> originPoint{rayNodes.front()};
    polyscope::registerPointCloud("origin", originPoint)->setPointRadius(0.01);
    if (hit) {
        const std::vector<std::array<float, 3>> hitPoint{rayNodes.back()};
        polyscope::registerPointCloud("hit", hitPoint)->setPointRadius(0.015);
    }
    polyscope::show();
}

} // namespace bvh
