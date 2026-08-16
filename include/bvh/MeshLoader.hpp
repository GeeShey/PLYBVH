#pragma once

#include <filesystem>

#include "bvh/Mesh.hpp"

namespace bvh {

[[nodiscard]] Mesh loadTriangulatedPly(const std::filesystem::path& path);

} // namespace bvh

