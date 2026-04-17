#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <glm/glm.hpp>

struct MeshVertex {
    glm::vec3 pos;
    glm::vec3 normal;
    glm::vec3 color;
};

struct LoadedModel {
    std::vector<MeshVertex> vertices;
    std::vector<uint32_t>   indices;
    glm::vec3               boundsMin{0.0f};
    glm::vec3               boundsMax{0.0f};
};

// Flattens every triangle primitive reachable from the glTF default scene
// into a single vertex + index buffer, baking node transforms into the
// vertex positions. Supports `.glb` (binary) and `.gltf` (text). Missing
// NORMAL attributes are synthesised from triangle faces. Missing vertex
// colours fall back to the material's PBR base color factor.
bool load_gltf_model(const std::string& path, LoadedModel& out, std::string& err);
