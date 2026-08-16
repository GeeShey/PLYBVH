#include <array>
#include <algorithm>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include <CLI/CLI.hpp>
#include <Eigen/Geometry>

#include "bvh/MeshLoader.hpp"
#include "bvh/Raycaster.hpp"
#ifdef BVH_ENABLE_VIEWER
#include "bvh/Viewer.hpp"
#endif

namespace {

void printVector(const Eigen::Vector3f& value) {
    std::cout << '[' << value.x() << ',' << value.y() << ',' << value.z() << ']';
}

bvh::Ray makeDeterministicDemoRay(const bvh::Mesh& mesh) {
    if (mesh.vertices.empty() || mesh.triangleCount() == 0) {
        throw std::runtime_error("Cannot create a demo ray for an empty mesh");
    }

    Eigen::Vector3f boundsMin = mesh.vertices.front();
    Eigen::Vector3f boundsMax = mesh.vertices.front();
    for (const Eigen::Vector3f& vertex : mesh.vertices) {
        boundsMin = boundsMin.cwiseMin(vertex);
        boundsMax = boundsMax.cwiseMax(vertex);
    }
    const float sceneScale = std::max((boundsMax - boundsMin).norm(), 1.0f);

    constexpr std::uint64_t fixedSeed = 0xC0FFEEULL;
    const std::size_t triangleCount = mesh.triangleCount();
    const std::size_t firstTriangle = static_cast<std::size_t>(fixedSeed % triangleCount);
    for (std::size_t attempt = 0; attempt < triangleCount; ++attempt) {
        const std::size_t triangleId = (firstTriangle + attempt) % triangleCount;
        const std::size_t indexOffset = triangleId * 3;
        const Eigen::Vector3f& a = mesh.vertices[mesh.indices[indexOffset]];
        const Eigen::Vector3f& b = mesh.vertices[mesh.indices[indexOffset + 1]];
        const Eigen::Vector3f& c = mesh.vertices[mesh.indices[indexOffset + 2]];
        const Eigen::Vector3f cross = (b - a).cross(c - a);
        const float crossLength = cross.norm();
        if (crossLength <= std::numeric_limits<float>::epsilon()) {
            continue;
        }

        const Eigen::Vector3f normal = cross / crossLength;
        const Eigen::Vector3f centroid = (a + b + c) / 3.0f;
        const float offset = std::max(sceneScale * 0.02f, 0.01f);
        return {
            centroid + normal * offset,
            -normal,
            0.0f,
            sceneScale * 2.0f,
        };
    }

    throw std::runtime_error("Mesh contains no non-degenerate triangle for a demo ray");
}

} // namespace

int main(int argc, char** argv) {
    CLI::App app{"Fast ray intersection against a triangulated PLY mesh"};
    argv = app.ensure_utf8(argv);

    std::string meshPath;
    std::array<float, 3> origin{};
    std::array<float, 3> direction{};
    float minDistance = 0.0f;
    float maxDistance = 1.0e30f;
    bool visualize = false;
    bool pause = false;
    bool demoRay = false;

    app.add_option("-m,--mesh", meshPath, "Triangulated PLY mesh")->required()->check(CLI::ExistingFile);
    CLI::Option* originOption = app.add_option("-o,--origin", origin, "Ray origin: x y z");
    CLI::Option* directionOption = app.add_option("-d,--direction", direction, "Ray direction: dx dy dz");
    app.add_option("--min-distance", minDistance, "Ignore hits closer than this distance")->check(CLI::NonNegativeNumber);
    app.add_option("--max-distance", maxDistance, "Maximum ray distance")->check(CLI::PositiveNumber);
    app.add_flag("--demo-ray", demoRay, "Generate a deterministic model-relative ray using a fixed seed");
    app.add_flag("--visualize", visualize, "Open the optional debug viewer");
    app.add_flag("--pause", pause, "Wait for Enter before exiting (useful when launching from Visual Studio)");

    CLI11_PARSE(app, argc, argv);

    if (!demoRay && (originOption->count() == 0 || directionOption->count() == 0)) {
        std::cerr << "site-raycast: provide both --origin and --direction, or use --demo-ray\n";
        return 2;
    }

    try {
        const bvh::Mesh mesh = bvh::loadTriangulatedPly(meshPath);
        const bvh::Ray query = demoRay
            ? makeDeterministicDemoRay(mesh)
            : bvh::Ray{
                Eigen::Vector3f(origin[0], origin[1], origin[2]),
                Eigen::Vector3f(direction[0], direction[1], direction[2]),
                minDistance,
                maxDistance,
            };

        const bvh::Raycaster raycaster(mesh);
        const std::optional<bvh::Hit> hit = raycaster.cast(query);

        std::cout << std::setprecision(9) << "{\"hit\":" << (hit ? "true" : "false");
        if (hit) {
            std::cout << ",\"position\":";
            printVector(hit->position);
            std::cout << ",\"distance\":" << hit->distance
                      << ",\"triangle_id\":" << hit->triangleId
                      << ",\"normal\":";
            printVector(hit->normal);
            std::cout << ",\"barycentric\":";
            printVector(hit->barycentric);
        }
        std::cout << "}\n";

        if (visualize) {
#ifdef BVH_ENABLE_VIEWER
            bvh::showDebugView(mesh, raycaster, query, hit);
#else
            std::cerr << "Visualization is not compiled in. Configure with the vs2022-viewer preset.\n";
            return 2;
#endif
        }
        if (pause) {
            std::cerr << "Press Enter to close...";
            std::cin.get();
        }
        return hit ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << "site-raycast: " << error.what() << '\n';
        return 2;
    }
}
