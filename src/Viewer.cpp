#include "bvh/Viewer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <unordered_set>
#include <vector>

#include <polyscope/curve_network.h>
#include <polyscope/options.h>
#include <polyscope/point_cloud.h>
#include <polyscope/polyscope.h>
#include <polyscope/surface_mesh.h>
#include <polyscope/view.h>

namespace bvh {
namespace {

using Point = std::array<float, 3>;

Point toPoint(const Eigen::Vector3f& value) {
    return {value.x(), value.y(), value.z()};
}

glm::vec3 toColor(const std::array<float, 3>& value) {
    return {value[0], value[1], value[2]};
}

std::vector<std::array<std::uint32_t, 2>> makeUniqueEdges(const Mesh& mesh) {
    std::vector<std::array<std::uint32_t, 2>> edges;
    edges.reserve(mesh.indices.size());
    std::unordered_set<std::uint64_t> seen;
    seen.reserve(mesh.indices.size());

    auto addEdge = [&](std::uint32_t first, std::uint32_t second) {
        const std::uint32_t low = std::min(first, second);
        const std::uint32_t high = std::max(first, second);
        const std::uint64_t key = (static_cast<std::uint64_t>(low) << 32U) | high;
        if (seen.insert(key).second) {
            edges.push_back({low, high});
        }
    };

    for (std::size_t index = 0; index < mesh.indices.size(); index += 3) {
        addEdge(mesh.indices[index], mesh.indices[index + 1]);
        addEdge(mesh.indices[index + 1], mesh.indices[index + 2]);
        addEdge(mesh.indices[index + 2], mesh.indices[index]);
    }
    return edges;
}

void drawAxisIndicator() {
    const ImGuiIO& io = ImGui::GetIO();
    const ImVec2 center(55.0f, io.DisplaySize.y - 55.0f);
    ImDrawList* drawList = ImGui::GetForegroundDrawList();
    drawList->AddCircleFilled(center, 38.0f, IM_COL32(20, 22, 26, 170));

    struct Axis {
        glm::vec3 direction;
        ImU32 color;
        const char* label;
    };
    const std::array<Axis, 3> axes{{
        {{1.0f, 0.0f, 0.0f}, IM_COL32(235, 75, 75, 255), "X"},
        {{0.0f, 1.0f, 0.0f}, IM_COL32(75, 220, 105, 255), "Y"},
        {{0.0f, 0.0f, 1.0f}, IM_COL32(75, 135, 245, 255), "Z"},
    }};

    const glm::mat4 viewMatrix = polyscope::view::getCameraViewMatrix();
    for (const Axis& axis : axes) {
        const glm::vec4 cameraDirection = viewMatrix * glm::vec4(axis.direction, 0.0f);
        ImVec2 screenDirection(cameraDirection.x, -cameraDirection.y);
        const float projectedLength = std::sqrt(
            screenDirection.x * screenDirection.x + screenDirection.y * screenDirection.y);
        if (projectedLength > 0.001f) {
            screenDirection.x /= projectedLength;
            screenDirection.y /= projectedLength;
        }

        const float lineLength = 8.0f + 24.0f * std::min(projectedLength, 1.0f);
        const ImVec2 endpoint(
            center.x + screenDirection.x * lineLength,
            center.y + screenDirection.y * lineLength);
        drawList->AddLine(center, endpoint, axis.color, 3.0f);
        drawList->AddCircleFilled(endpoint, 3.5f, axis.color);
        drawList->AddText({endpoint.x + 5.0f, endpoint.y - 8.0f}, axis.color, axis.label);
    }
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
    bool wireframe = false;
    bool xrayOverlays = false;
    int bvhDisplayMode = 0;
    int bvhLevel = 4;
    int maximumBvhLevel = 0;
    bool includeParentBvhLevels = true;
    std::size_t displayedBoxCount = 0;
    std::size_t intersectedBoxCount = 0;
    std::optional<Hit> hit;
    bool directionValid = true;
};

struct BoxGeometry {
    std::vector<Point> points;
    std::vector<std::array<std::uint32_t, 2>> edges;
};

void appendBox(BoxGeometry& geometry, const BvhNodeBounds& bounds) {
    const std::uint32_t base = static_cast<std::uint32_t>(geometry.points.size());
    const Eigen::Vector3f& low = bounds.minimum;
    const Eigen::Vector3f& high = bounds.maximum;
    geometry.points.insert(geometry.points.end(), {
        {low.x(), low.y(), low.z()},
        {high.x(), low.y(), low.z()},
        {high.x(), high.y(), low.z()},
        {low.x(), high.y(), low.z()},
        {low.x(), low.y(), high.z()},
        {high.x(), low.y(), high.z()},
        {high.x(), high.y(), high.z()},
        {low.x(), high.y(), high.z()},
    });

    constexpr std::array<std::array<std::uint32_t, 2>, 12> boxEdges{{
        {0, 1}, {1, 2}, {2, 3}, {3, 0},
        {4, 5}, {5, 6}, {6, 7}, {7, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7},
    }};
    for (const auto& edge : boxEdges) {
        geometry.edges.push_back({base + edge[0], base + edge[1]});
    }
}

bool rayIntersectsBounds(
    const Eigen::Vector3f& origin,
    const Eigen::Vector3f& direction,
    float minimumDistance,
    float maximumDistance,
    const BvhNodeBounds& bounds) {
    float nearDistance = minimumDistance;
    float farDistance = maximumDistance;
    for (int axis = 0; axis < 3; ++axis) {
        if (std::abs(direction[axis]) <= std::numeric_limits<float>::epsilon()) {
            if (origin[axis] < bounds.minimum[axis] || origin[axis] > bounds.maximum[axis]) {
                return false;
            }
            continue;
        }

        float first = (bounds.minimum[axis] - origin[axis]) / direction[axis];
        float second = (bounds.maximum[axis] - origin[axis]) / direction[axis];
        if (first > second) {
            std::swap(first, second);
        }
        nearDistance = std::max(nearDistance, first);
        farDistance = std::min(farDistance, second);
        if (nearDistance > farDistance) {
            return false;
        }
    }
    return true;
}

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
    const float originSliderMin = std::min(boundsMin.minCoeff(), ray.origin.minCoeff()) - missRayLength * 0.25f;
    const float originSliderMax = std::max(boundsMax.maxCoeff(), ray.origin.maxCoeff()) + missRayLength * 0.25f;
    const float cameraDistance = missRayLength * 1.25f;
    const Eigen::Vector3f eigenCenter = (boundsMin + boundsMax) * 0.5f;
    const glm::vec3 sceneCenter(eigenCenter.x(), eigenCenter.y(), eigenCenter.z());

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
    polyscope::SurfaceMesh* meshView = polyscope::registerSurfaceMesh("site", positions, faces);
    meshView->setSurfaceColor({0.65f, 0.67f, 0.7f});

    const std::vector<std::array<std::uint32_t, 2>> meshEdges = makeUniqueEdges(mesh);
    polyscope::CurveNetwork* wireframeView =
        polyscope::registerCurveNetwork("mesh wireframe", positions, meshEdges);
    wireframeView->setRadius(0.00035f)->setColor({0.16f, 0.18f, 0.21f});
    wireframeView->setEnabled(false);

    polyscope::CurveNetwork* rayView = polyscope::registerCurveNetwork("ray", rayNodes, rayEdges);
    rayView->setRadius(state.rayRadius)->setColor(toColor(state.rayColor));

    std::vector<Point> originPoint{toPoint(ray.origin)};
    polyscope::PointCloud* originView = polyscope::registerPointCloud("origin", originPoint);
    originView->setPointRadius(state.originRadius)->setPointColor(toColor(state.originColor));

    std::vector<Point> hitPoint{toPoint(initialEnd)};
    polyscope::PointCloud* hitView = polyscope::registerPointCloud("hit", hitPoint);
    hitView->setPointRadius(state.hitRadius)->setPointColor(toColor(state.hitColor));
    hitView->setEnabled(initialHit.has_value());

    std::vector<BvhNodeBounds> bvhBounds;
    polyscope::CurveNetwork* allBvhBoxesView = nullptr;
    polyscope::CurveNetwork* intersectedBvhBoxesView = nullptr;
    int builtAllBoxesLevel = -1;
    bool builtAllBoxesIncludeParents = false;
    std::function<void()> updateBvhDisplay;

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

        if (updateBvhDisplay) {
            updateBvhDisplay();
        }
    };

    updateBvhDisplay = [&]() {
        if (state.bvhDisplayMode == 0) {
            if (allBvhBoxesView) {
                allBvhBoxesView->setEnabled(false);
            }
            if (intersectedBvhBoxesView) {
                intersectedBvhBoxesView->setEnabled(false);
            }
            state.intersectedBoxCount = 0;
            return;
        }

        if (bvhBounds.empty()) {
            bvhBounds = raycaster.debugBvhBounds();
            for (const BvhNodeBounds& bounds : bvhBounds) {
                state.maximumBvhLevel = std::max(
                    state.maximumBvhLevel, static_cast<int>(bounds.depth));
            }
            state.bvhLevel = std::min(state.bvhLevel, state.maximumBvhLevel);
        }

        auto belongsToSelectedLevel = [&](const BvhNodeBounds& bounds) {
            const int depth = static_cast<int>(bounds.depth);
            if (state.includeParentBvhLevels) {
                return depth <= state.bvhLevel;
            }
            return depth == state.bvhLevel ||
                (bounds.triangleCount > 0 && depth < state.bvhLevel);
        };

        state.displayedBoxCount = static_cast<std::size_t>(std::count_if(
            bvhBounds.begin(), bvhBounds.end(), belongsToSelectedLevel));

        if (state.bvhDisplayMode == 1 &&
            (builtAllBoxesLevel != state.bvhLevel ||
             builtAllBoxesIncludeParents != state.includeParentBvhLevels)) {
            if (allBvhBoxesView) {
                polyscope::removeCurveNetwork("all BVH boxes");
                allBvhBoxesView = nullptr;
            }
            BoxGeometry allGeometry;
            allGeometry.points.reserve(state.displayedBoxCount * 8);
            allGeometry.edges.reserve(state.displayedBoxCount * 12);
            for (const BvhNodeBounds& bounds : bvhBounds) {
                if (belongsToSelectedLevel(bounds)) {
                    appendBox(allGeometry, bounds);
                }
            }
            allBvhBoxesView = polyscope::registerCurveNetwork(
                "all BVH boxes", allGeometry.points, allGeometry.edges);
            allBvhBoxesView->setRadius(0.00012f)->setColor({0.22f, 0.5f, 0.72f});
            builtAllBoxesLevel = state.bvhLevel;
            builtAllBoxesIncludeParents = state.includeParentBvhLevels;
        }
        if (allBvhBoxesView) {
            allBvhBoxesView->setEnabled(state.bvhDisplayMode == 1);
        }

        if (intersectedBvhBoxesView) {
            polyscope::removeCurveNetwork("intersected BVH boxes");
            intersectedBvhBoxesView = nullptr;
        }

        BoxGeometry intersectedGeometry;
        if (state.directionValid) {
            const Eigen::Vector3f origin(state.origin[0], state.origin[1], state.origin[2]);
            const Eigen::Vector3f direction(
                state.direction[0], state.direction[1], state.direction[2]);
            const Eigen::Vector3f normalizedDirection = direction.normalized();
            const float maximumDistance = state.hit ? state.hit->distance : ray.maxDistance;
            for (const BvhNodeBounds& bounds : bvhBounds) {
                if (belongsToSelectedLevel(bounds) && rayIntersectsBounds(
                        origin, normalizedDirection, ray.minDistance, maximumDistance, bounds)) {
                    appendBox(intersectedGeometry, bounds);
                }
            }
        }
        state.intersectedBoxCount = intersectedGeometry.points.size() / 8;

        if (!intersectedGeometry.points.empty()) {
            intersectedBvhBoxesView = polyscope::registerCurveNetwork(
                "intersected BVH boxes", intersectedGeometry.points, intersectedGeometry.edges);
            intersectedBvhBoxesView->setRadius(0.00055f)->setColor({1.0f, 0.25f, 0.05f});
        }
    };

    auto resetCamera = [&](const glm::vec3& viewAxis, const glm::vec3& upAxis, polyscope::UpDir upDirection) {
        polyscope::view::setNavigateStyle(polyscope::NavigateStyle::Turntable, false);
        polyscope::view::setUpDir(upDirection, false);
        polyscope::view::lookAt(sceneCenter + viewAxis * cameraDistance, sceneCenter, upAxis, false);
    };

    polyscope::state::userCallback = [&]() {
        drawAxisIndicator();
        ImGui::PushItemWidth(-1.0f);

        ImGui::Text("Vertices: %zu    Triangles: %zu", mesh.vertices.size(), mesh.triangleCount());

        ImGui::SeparatorText("Display");
        if (ImGui::Checkbox("Wireframe mesh", &state.wireframe)) {
            meshView->setEnabled(!state.wireframe);
            wireframeView->setEnabled(state.wireframe);
        }
        if (ImGui::Checkbox("X-ray ray and markers", &state.xrayOverlays)) {
            meshView->setTransparency(state.xrayOverlays ? 0.18f : 1.0f);
        }

        constexpr const char* bvhModes[] = {"Off", "All boxes", "Intersected only"};
        if (ImGui::Combo("BVH boxes", &state.bvhDisplayMode, bvhModes, 3)) {
            updateBvhDisplay();
        }
        if (state.bvhDisplayMode != 0) {
            if (ImGui::SliderInt(
                    "BVH level", &state.bvhLevel, 0, state.maximumBvhLevel)) {
                updateBvhDisplay();
            }
            if (ImGui::Checkbox("Include parent levels", &state.includeParentBvhLevels)) {
                updateBvhDisplay();
            }
            ImGui::Text("Level boxes: %zu    Intersected: %zu",
                state.displayedBoxCount, state.intersectedBoxCount);
            ImGui::TextDisabled(state.includeParentBvhLevels
                ? "Showing levels 0 through the selection"
                : "Showing only the selected hierarchy cut");
        }

        ImGui::SeparatorText("Camera plane");
        if (ImGui::Button("XY (Top)")) {
            resetCamera({0.0f, 0.0f, 1.0f}, {0.0f, 1.0f, 0.0f}, polyscope::UpDir::YUp);
        }
        ImGui::SameLine();
        if (ImGui::Button("XZ (Front)")) {
            resetCamera({0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, polyscope::UpDir::ZUp);
        }
        ImGui::SameLine();
        if (ImGui::Button("YZ (Side)")) {
            resetCamera({1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, polyscope::UpDir::ZUp);
        }

        ImGui::SeparatorText("Ray position");
        bool rayChanged = ImGui::SliderFloat3(
            "Origin", state.origin.data(), originSliderMin, originSliderMax, "%.5f");
        rayChanged |= ImGui::SliderFloat3(
            "Direction", state.direction.data(), -1.0f, 1.0f, "%.5f");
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
