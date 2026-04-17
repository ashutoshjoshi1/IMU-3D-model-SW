#include "ModelLoader.h"

#define TINYGLTF_IMPLEMENTATION
#define TINYGLTF_NO_STB_IMAGE
#define TINYGLTF_NO_STB_IMAGE_WRITE
#define TINYGLTF_NO_EXTERNAL_IMAGE
#include <tiny_gltf.h>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <cstring>
#include <limits>

namespace {

constexpr glm::vec3 kFallbackBaseColor{0.82f, 0.82f, 0.85f};

// We don't upload textures — we only care about geometry + vertex colors +
// material base color. tinygltf still insists on an image-decoder callback
// being registered though, so hand it a no-op that just records the raw byte
// range and succeeds without decoding anything.
bool noop_load_image_data(tinygltf::Image* /*image*/, const int /*image_idx*/,
                          std::string* /*err*/, std::string* /*warn*/,
                          int /*req_width*/, int /*req_height*/,
                          const unsigned char* /*bytes*/, int /*size*/,
                          void* /*user_data*/) {
    return true;
}

bool ends_with(const std::string& s, const std::string& suffix) {
    if (suffix.size() > s.size()) return false;
    return std::equal(suffix.rbegin(), suffix.rend(), s.rbegin(),
                      [](char a, char b) { return std::tolower(a) == std::tolower(b); });
}

glm::mat4 node_transform(const tinygltf::Node& node) {
    if (node.matrix.size() == 16) {
        glm::mat4 m;
        for (int i = 0; i < 16; ++i) {
            glm::value_ptr(m)[i] = static_cast<float>(node.matrix[i]);
        }
        return m;
    }
    glm::vec3 t{0.0f};
    glm::vec3 s{1.0f};
    glm::quat r{1.0f, 0.0f, 0.0f, 0.0f};
    if (node.translation.size() == 3) {
        t = glm::vec3(node.translation[0], node.translation[1], node.translation[2]);
    }
    if (node.scale.size() == 3) {
        s = glm::vec3(node.scale[0], node.scale[1], node.scale[2]);
    }
    if (node.rotation.size() == 4) {
        r = glm::quat(static_cast<float>(node.rotation[3]),
                      static_cast<float>(node.rotation[0]),
                      static_cast<float>(node.rotation[1]),
                      static_cast<float>(node.rotation[2]));
    }
    return glm::translate(glm::mat4(1.0f), t) *
           glm::mat4_cast(r) *
           glm::scale(glm::mat4(1.0f), s);
}

struct TypedAccessor {
    const uint8_t* data = nullptr;
    size_t         count = 0;
    size_t         stride = 0;
    int            componentType = 0;
    int            type = 0;
};

TypedAccessor view_accessor(const tinygltf::Model& model, int accessorIndex) {
    TypedAccessor a;
    if (accessorIndex < 0) return a;
    const auto& acc = model.accessors[accessorIndex];
    if (acc.bufferView < 0) return a;
    const auto& bv  = model.bufferViews[acc.bufferView];
    const auto& buf = model.buffers[bv.buffer];
    a.data = buf.data.data() + bv.byteOffset + acc.byteOffset;
    a.count = acc.count;
    a.componentType = acc.componentType;
    a.type = acc.type;
    size_t elemSize = 0;
    switch (acc.componentType) {
        case TINYGLTF_COMPONENT_TYPE_BYTE:
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE:  elemSize = 1; break;
        case TINYGLTF_COMPONENT_TYPE_SHORT:
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT: elemSize = 2; break;
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_INT:
        case TINYGLTF_COMPONENT_TYPE_FLOAT:          elemSize = 4; break;
        default:                                     elemSize = 0; break;
    }
    int components = 1;
    switch (acc.type) {
        case TINYGLTF_TYPE_SCALAR: components = 1; break;
        case TINYGLTF_TYPE_VEC2:   components = 2; break;
        case TINYGLTF_TYPE_VEC3:   components = 3; break;
        case TINYGLTF_TYPE_VEC4:   components = 4; break;
        case TINYGLTF_TYPE_MAT4:   components = 16; break;
        default:                   components = 1; break;
    }
    size_t tightStride = elemSize * static_cast<size_t>(components);
    a.stride = bv.byteStride > 0 ? bv.byteStride : tightStride;
    return a;
}

glm::vec3 read_vec3(const TypedAccessor& a, size_t i) {
    const auto* p = reinterpret_cast<const float*>(a.data + i * a.stride);
    return glm::vec3(p[0], p[1], p[2]);
}

glm::vec4 read_color(const TypedAccessor& a, size_t i) {
    const auto* base = a.data + i * a.stride;
    int comps = (a.type == TINYGLTF_TYPE_VEC4) ? 4 : 3;
    glm::vec4 c(1.0f);
    if (a.componentType == TINYGLTF_COMPONENT_TYPE_FLOAT) {
        const auto* p = reinterpret_cast<const float*>(base);
        for (int k = 0; k < comps; ++k) c[k] = p[k];
    } else if (a.componentType == TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT) {
        const auto* p = reinterpret_cast<const uint16_t*>(base);
        for (int k = 0; k < comps; ++k) c[k] = p[k] / 65535.0f;
    } else if (a.componentType == TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE) {
        const auto* p = reinterpret_cast<const uint8_t*>(base);
        for (int k = 0; k < comps; ++k) c[k] = p[k] / 255.0f;
    }
    return c;
}

uint32_t read_index(const TypedAccessor& a, size_t i) {
    const auto* p = a.data + i * a.stride;
    switch (a.componentType) {
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_BYTE:
            return static_cast<uint32_t>(*reinterpret_cast<const uint8_t*>(p));
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_SHORT:
            return static_cast<uint32_t>(*reinterpret_cast<const uint16_t*>(p));
        case TINYGLTF_COMPONENT_TYPE_UNSIGNED_INT:
            return *reinterpret_cast<const uint32_t*>(p);
        default:
            return 0;
    }
}

void synthesise_flat_normals(std::vector<MeshVertex>& verts,
                             const std::vector<uint32_t>& indices,
                             uint32_t triStart, uint32_t triEnd) {
    for (uint32_t k = triStart; k + 2 < triEnd; k += 3) {
        MeshVertex& a = verts[indices[k + 0]];
        MeshVertex& b = verts[indices[k + 1]];
        MeshVertex& c = verts[indices[k + 2]];
        glm::vec3 n = glm::normalize(glm::cross(b.pos - a.pos, c.pos - a.pos));
        a.normal = n;
        b.normal = n;
        c.normal = n;
    }
}

struct LoadDiagnostics {
    int primitivesSeen        = 0;
    int skippedNonTriangle    = 0;
    int skippedNoPosition     = 0;
    int skippedEmptyAccessor  = 0;
    bool sawDracoExtension    = false;
    bool sawMeshoptExtension  = false;
};

void extract_primitive(const tinygltf::Model& model,
                       const tinygltf::Primitive& prim,
                       const glm::mat4& worldXf,
                       LoadedModel& out,
                       glm::vec3& minBound,
                       glm::vec3& maxBound,
                       LoadDiagnostics& diag) {
    ++diag.primitivesSeen;

    if (prim.extensions.count("KHR_draco_mesh_compression")) {
        diag.sawDracoExtension = true;
    }
    if (prim.extensions.count("EXT_meshopt_compression")) {
        diag.sawMeshoptExtension = true;
    }

    // Per spec, mode defaults to 4 (TRIANGLES). tinygltf leaves it at -1 when
    // the JSON omits the field, which we treat as the default.
    const int mode = prim.mode;
    const bool isTriangles = (mode == TINYGLTF_MODE_TRIANGLES || mode == -1);
    if (!isTriangles) {
        ++diag.skippedNonTriangle;
        return;
    }

    auto posIt = prim.attributes.find("POSITION");
    if (posIt == prim.attributes.end()) {
        ++diag.skippedNoPosition;
        return;
    }
    TypedAccessor pos = view_accessor(model, posIt->second);
    if (pos.data == nullptr || pos.count == 0) {
        ++diag.skippedEmptyAccessor;
        return;
    }

    TypedAccessor nrm{};
    auto nrmIt = prim.attributes.find("NORMAL");
    if (nrmIt != prim.attributes.end()) {
        nrm = view_accessor(model, nrmIt->second);
    }

    TypedAccessor col{};
    auto colIt = prim.attributes.find("COLOR_0");
    if (colIt != prim.attributes.end()) {
        col = view_accessor(model, colIt->second);
    }

    glm::vec3 baseColor = kFallbackBaseColor;
    if (prim.material >= 0 &&
        static_cast<size_t>(prim.material) < model.materials.size()) {
        const auto& bcf = model.materials[prim.material].pbrMetallicRoughness.baseColorFactor;
        if (bcf.size() >= 3) {
            baseColor = glm::vec3(static_cast<float>(bcf[0]),
                                  static_cast<float>(bcf[1]),
                                  static_cast<float>(bcf[2]));
        }
    }

    const glm::mat3 normXf = glm::transpose(glm::inverse(glm::mat3(worldXf)));
    const uint32_t  vertBase = static_cast<uint32_t>(out.vertices.size());

    out.vertices.reserve(out.vertices.size() + pos.count);
    for (size_t i = 0; i < pos.count; ++i) {
        MeshVertex v;
        glm::vec3 localPos = read_vec3(pos, i);
        glm::vec4 worldPos = worldXf * glm::vec4(localPos, 1.0f);
        v.pos = glm::vec3(worldPos);

        if (nrm.data) {
            v.normal = glm::normalize(normXf * read_vec3(nrm, i));
        } else {
            v.normal = glm::vec3(0.0f);  // filled in below
        }

        if (col.data) {
            glm::vec4 c = read_color(col, i);
            v.color = glm::vec3(c);
        } else {
            v.color = baseColor;
        }

        minBound = glm::min(minBound, v.pos);
        maxBound = glm::max(maxBound, v.pos);
        out.vertices.push_back(v);
    }

    uint32_t indexStart = static_cast<uint32_t>(out.indices.size());
    if (prim.indices >= 0) {
        TypedAccessor idx = view_accessor(model, prim.indices);
        out.indices.reserve(out.indices.size() + idx.count);
        for (size_t i = 0; i < idx.count; ++i) {
            out.indices.push_back(vertBase + read_index(idx, i));
        }
    } else {
        out.indices.reserve(out.indices.size() + pos.count);
        for (size_t i = 0; i < pos.count; ++i) {
            out.indices.push_back(vertBase + static_cast<uint32_t>(i));
        }
    }

    if (!nrm.data) {
        synthesise_flat_normals(out.vertices, out.indices,
                                indexStart,
                                static_cast<uint32_t>(out.indices.size()));
    }
}

void walk_node(const tinygltf::Model& model, int nodeIdx,
               const glm::mat4& parentXf, LoadedModel& out,
               glm::vec3& minBound, glm::vec3& maxBound,
               LoadDiagnostics& diag) {
    if (nodeIdx < 0 ||
        static_cast<size_t>(nodeIdx) >= model.nodes.size()) return;
    const auto& node = model.nodes[nodeIdx];
    glm::mat4 worldXf = parentXf * node_transform(node);

    if (node.mesh >= 0 &&
        static_cast<size_t>(node.mesh) < model.meshes.size()) {
        const auto& mesh = model.meshes[node.mesh];
        for (const auto& prim : mesh.primitives) {
            extract_primitive(model, prim, worldXf, out, minBound, maxBound, diag);
        }
    }
    for (int child : node.children) {
        walk_node(model, child, worldXf, out, minBound, maxBound, diag);
    }
}

}  // namespace

bool load_gltf_model(const std::string& path, LoadedModel& out, std::string& err) {
    out = {};

    tinygltf::Model  model;
    tinygltf::TinyGLTF loader;
    loader.SetImageLoader(noop_load_image_data, nullptr);
    std::string loaderErr;
    std::string loaderWarn;

    bool ok = ends_with(path, ".glb")
                  ? loader.LoadBinaryFromFile(&model, &loaderErr, &loaderWarn, path)
                  : loader.LoadASCIIFromFile (&model, &loaderErr, &loaderWarn, path);
    if (!ok) {
        err = loaderErr.empty() ? "failed to parse glTF/GLB" : loaderErr;
        return false;
    }

    glm::vec3 minBound{ std::numeric_limits<float>::max()};
    glm::vec3 maxBound{-std::numeric_limits<float>::max()};
    LoadDiagnostics diag;

    // 1) Default scene (preferred path — respects node transforms).
    if (!model.scenes.empty()) {
        int sceneIdx = (model.defaultScene >= 0) ? model.defaultScene : 0;
        for (int rootIdx : model.scenes[sceneIdx].nodes) {
            walk_node(model, rootIdx, glm::mat4(1.0f),
                      out, minBound, maxBound, diag);
        }
    }

    // 2) Fallback: every scene's roots (some exporters omit defaultScene).
    if (out.vertices.empty()) {
        for (const auto& scene : model.scenes) {
            for (int rootIdx : scene.nodes) {
                walk_node(model, rootIdx, glm::mat4(1.0f),
                          out, minBound, maxBound, diag);
            }
        }
    }

    // 3) Fallback: walk every node flatly. Catches files where no scene
    //    references the root node at all.
    if (out.vertices.empty()) {
        for (size_t i = 0; i < model.nodes.size(); ++i) {
            walk_node(model, static_cast<int>(i), glm::mat4(1.0f),
                      out, minBound, maxBound, diag);
        }
    }

    // 4) Last resort: dump every mesh with identity transform. Loses node-
    //    level TRS but at least shows something.
    if (out.vertices.empty()) {
        for (const auto& mesh : model.meshes) {
            for (const auto& prim : mesh.primitives) {
                extract_primitive(model, prim, glm::mat4(1.0f),
                                  out, minBound, maxBound, diag);
            }
        }
    }

    if (out.vertices.empty()) {
        std::string detail;
        if (diag.sawDracoExtension) {
            detail = " (file uses KHR_draco_mesh_compression, which this "
                     "loader does not decode — re-export without Draco)";
        } else if (diag.sawMeshoptExtension) {
            detail = " (file uses EXT_meshopt_compression, which this "
                     "loader does not decode — re-export without meshopt)";
        } else if (diag.primitivesSeen == 0) {
            detail = " (no primitives found in any mesh)";
        } else {
            char buf[192];
            std::snprintf(buf, sizeof(buf),
                          " (saw %d primitive(s); skipped non-triangle:%d, "
                          "no-POSITION:%d, empty-accessor:%d)",
                          diag.primitivesSeen, diag.skippedNonTriangle,
                          diag.skippedNoPosition, diag.skippedEmptyAccessor);
            detail = buf;
        }
        if (!loaderWarn.empty()) detail += "; loader warn: " + loaderWarn;
        err = "glTF scene had no triangle geometry" + detail;
        return false;
    }

    out.boundsMin = minBound;
    out.boundsMax = maxBound;
    return true;
}
