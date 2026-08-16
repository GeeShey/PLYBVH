#include "bvh/MeshLoader.hpp"

#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>

#include <tinyply.h>

namespace bvh {
namespace {

template <typename Destination, typename Source>
void copyScalars(const tinyply::PlyData& data, std::vector<Destination>& output) {
    const auto* source = reinterpret_cast<const Source*>(data.buffer.get_const());
    for (std::size_t i = 0; i < output.size(); ++i) {
        output[i] = static_cast<Destination>(source[i]);
    }
}

template <typename Destination>
void copyByType(const tinyply::PlyData& data, std::vector<Destination>& output) {
    switch (data.t) {
    case tinyply::Type::INT8: copyScalars<Destination, std::int8_t>(data, output); break;
    case tinyply::Type::UINT8: copyScalars<Destination, std::uint8_t>(data, output); break;
    case tinyply::Type::INT16: copyScalars<Destination, std::int16_t>(data, output); break;
    case tinyply::Type::UINT16: copyScalars<Destination, std::uint16_t>(data, output); break;
    case tinyply::Type::INT32: copyScalars<Destination, std::int32_t>(data, output); break;
    case tinyply::Type::UINT32: copyScalars<Destination, std::uint32_t>(data, output); break;
    case tinyply::Type::FLOAT32: copyScalars<Destination, float>(data, output); break;
    case tinyply::Type::FLOAT64: copyScalars<Destination, double>(data, output); break;
    default: throw std::runtime_error("Unsupported PLY scalar type");
    }
}

} // namespace

Mesh loadTriangulatedPly(const std::filesystem::path& path) {
    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        throw std::runtime_error("Could not open PLY file: " + path.string());
    }

    tinyply::PlyFile file;
    file.parse_header(stream);

    std::shared_ptr<tinyply::PlyData> vertexData;
    std::shared_ptr<tinyply::PlyData> faceData;
    try {
        vertexData = file.request_properties_from_element("vertex", {"x", "y", "z"});
        faceData = file.request_properties_from_element("face", {"vertex_indices"}, 3);
    } catch (const std::exception& error) {
        throw std::runtime_error("PLY must contain xyz vertices and triangular vertex_indices: "
                                 + std::string(error.what()));
    }

    file.read(stream);
    if (!vertexData || !faceData || vertexData->count == 0 || faceData->count == 0) {
        throw std::runtime_error("PLY contains no usable vertices or faces");
    }

    std::vector<float> coordinates(vertexData->count * 3);
    copyByType(*vertexData, coordinates);

    Mesh mesh;
    mesh.vertices.reserve(vertexData->count);
    for (std::size_t i = 0; i < vertexData->count; ++i) {
        mesh.vertices.emplace_back(coordinates[i * 3], coordinates[i * 3 + 1], coordinates[i * 3 + 2]);
    }

    mesh.indices.resize(faceData->count * 3);
    copyByType(*faceData, mesh.indices);
    for (const std::uint32_t index : mesh.indices) {
        if (index >= mesh.vertices.size()) {
            throw std::runtime_error("PLY face references a vertex outside the vertex array");
        }
    }

    return mesh;
}

} // namespace bvh
