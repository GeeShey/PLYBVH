#include "bvh/Viewer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include <polyscope/curve_network.h>
#include <polyscope/options.h>
#include <polyscope/point_cloud.h>
#include <polyscope/polyscope.h>
#include <polyscope/surface_mesh.h>

namespace bvh {
namespace {

using Point = std::array<float, 3>;

Point toPoint(const Eigen::Vector3f& value) {
    return {value.x(), value.y(), value.z()};
}

glm::vec3 toColor(const std::array<float, 3>& value) {
    return {value[0], value[1], value[2]};
}

struct ViewerState {
    std::array<float, 3> origin{};
    std::array<float, 3> direction{};
    std::array<float, 3> rayColor{1.0f, 0.65f, 0.05f};
    std::array<float, 3> originColor{0.1f, 0.55f, 1.0f};
    std::array<float, 3> hitColor{1.0f, 0.15f, 0.15f};
    float rayRadius = 0.003f;
    float originRadius = 0.012f;
    float hitRadius = 0.015f;
    std::optional<Hit> hit;
    bool directionValid = true;
};

} // namespace

void showDebugView(
    const Mesh& mesh,
    const Raycaster& raycaster,
    const Ray& ray,
    const std::optional<Hit>& initialHit) {
    std::vector<Point> positions;
    positions.reserve(mesh.vertices.size());
    for (const Eigen::Vector3f& vertex : mesh.vertices) {
        positions.push_back(toPoint(vertex));
    }

    std::vector<std::array<std::uint32_t, 3>> faces;
    faces.reserve(mesh.triangleCount());
    for (std::size_t i = 0; i < mesh.indices.size(); i += 3) {
        faces.push_back({mesh.indices[i], mesh.indices[i + 1], mesh.indices[i + 2]});
    }

    Eigen::Vector3f boundsMin = mesh.vertices.front();
    Eigen::Vector3f boundsMax = mesh.vertices.front();
    for (const Eigen::Vector3f& vertex : mesh.vertices) {
        boundsMin = boundsMin.cwiseMin(vertex);
        boundsMax = boundsMax.cwiseMax(vertex);
    }
    const float missRayLength = std::max((boundsMax - boundsMin).norm(), 1.0f);

    ViewerState state;
    state.origin = toPoint(ray.origin);
    state.direction = toPoint(ray.direction);
    state.hit = initialHit;

    const Eigen::Vector3f initialDirection = ray.direction.normalized();
    const Eigen::Vector3f initialEnd = initialHit
        ? initialHit->position
        : ray.origin + initialDirection * missRayLength;
    std::vector<Point> rayNodes{toPoint(ray.origin), toPoint(initialEnd)};
    const std::vector<std::array<std::uint32_t, 2>> rayEdges{{0, 1}};

    polyscope::options::programName = "Site Raycast";
    polyscope::options::groundPlaneMode = polyscope::GroundPlaneMode::None;
    polyscope::options::buildDefaultGuiPanels = false;
    polyscope::options::rightGuiPaneWidth = 300;
    polyscope::options::displayMessagePopups = false;
    polyscope::init();
    polyscope::registerSurfaceMesh("site", positions, faces)
        ->setSurfaceColor({0.65f, 0.67f, 0.7f});
    polyscope::CurveNetwork* rayView = polyscope::registerCurveNetwork("ray", rayNodes, rayEdges);
    rayView->setRadius(state.rayRadius)->setColor(toColor(state.rayColor));

    std::vector<Point> originPoint{toPoint(ray.origin)};
    polyscope::PointCloud* originView = polyscope::registerPointCloud("origin", originPoint);
    originView->setPointRadius(state.originRadius)->setPointColor(toColor(state.originColor));

    std::vector<Point> hitPoint{toPoint(initialEnd)};
    polyscope::PointCloud* hitView = polyscope::registerPointCloud("hit", hitPoint);
    hitView->setPointRadius(state.hitRadius)->setPointColor(toColor(state.hitColor));
    hitView->setEnabled(initialHit.has_value());

    auto updateRaycast = [&]() {
        const Eigen::Vector3f origin(state.origin[0], state.origin[1], state.origin[2]);
        const Eigen::Vector3f direction(state.direction[0], state.direction[1], state.direction[2]);
        const float directionLength = direction.norm();
        state.directionValid = origin.allFinite() && std::isfinite(directionLength) &&
            directionLength > std::numeric_limits<float>::epsilon();

        state.hit.reset();
        Eigen::Vector3f end = origin;
        if (state.directionValid) {
            const Ray updatedRay{origin, direction, ray.minDistance, ray.maxDistance};
            state.hit = raycaster.cast(updatedRay);
            end = state.hit
                ? state.hit->position
                : origin + direction.normalized() * missRayLength;
        }

        originPoint[0] = toPoint(origin);
        rayNodes[0] = toPoint(origin);
        rayNodes[1] = toPoint(end);
        originView->updatePointPositions(originPoint);
        rayView->updateNodePositions(rayNodes);

        if (state.hit) {
            hitPoint[0] = toPoint(state.hit->position);
            hitView->updatePointPositions(hitPoint);
            hitView->setEnabled(true);
        } else {
            hitView->setEnabled(false);
        }
    };

    polyscope::state::userCallback = [&]() {
        ImGui::PushItemWidth(-1.0f);

        bool rayChanged = ImGui::InputFloat3("Origin", state.origin.data(), "%.5f");
        rayChanged |= ImGui::InputFloat3("Direction", state.direction.data(), "%.5f");
        if (rayChanged) {
            updateRaycast();
        }

        ImGui::SeparatorText("Ray");
        if (ImGui::DragFloat("Radius##ray", &state.rayRadius, 0.0001f, 0.0001f, 0.1f, "%.4f")) {
            rayView->setRadius(state.rayRadius);
        }
        if (ImGui::ColorEdit3("Color##ray", state.rayColor.data())) {
            rayView->setColor(toColor(state.rayColor));
        }

        ImGui::SeparatorText("Origin marker");
        if (ImGui::DragFloat("Radius##origin", &state.originRadius, 0.0001f, 0.0001f, 0.1f, "%.4f")) {
            originView->setPointRadius(state.originRadius);
        }
        if (ImGui::ColorEdit3("Color##origin", state.originColor.data())) {
            originView->setPointColor(toColor(state.originColor));
        }

        ImGui::SeparatorText("Hit marker");
        if (ImGui::DragFloat("Radius##hit", &state.hitRadius, 0.0001f, 0.0001f, 0.1f, "%.4f")) {
            hitView->setPointRadius(state.hitRadius);
        }
        if (ImGui::ColorEdit3("Color##hit", state.hitColor.data())) {
            hitView->setPointColor(toColor(state.hitColor));
        }

        ImGui::Separator();
        if (!state.directionValid) {
            ImGui::TextColored({1.0f, 0.35f, 0.2f, 1.0f}, "Direction must be non-zero");
        } else if (state.hit) {
            ImGui::Text("Hit: %.5f, %.5f, %.5f",
                state.hit->position.x(), state.hit->position.y(), state.hit->position.z());
        } else {
            ImGui::TextUnformatted("No hit");
        }

        ImGui::PopItemWidth();
    };

    polyscope::show();
    polyscope::state::userCallback = nullptr;
}

} // namespace bvh
