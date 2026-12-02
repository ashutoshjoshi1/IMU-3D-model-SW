#include "Renderer.h"

#include "ModelLoader.h"

#include <glad/gl.h>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <vector>

namespace {

constexpr const char* kVertexShader = R"(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec3 aColor;

uniform mat4 uMvp;
uniform mat3 uNormalMatrix;

out vec3 vColor;
out vec3 vNormalWorld;

void main() {
    vColor = aColor;
    vNormalWorld = normalize(uNormalMatrix * aNormal);
    gl_Position = uMvp * vec4(aPos, 1.0);
}
)";

constexpr const char* kFragmentShader = R"(#version 330 core
in vec3 vColor;
in vec3 vNormalWorld;

uniform bool uUnlit;

out vec4 FragColor;

void main() {
    if (uUnlit) {
        FragColor = vec4(vColor, 1.0);
        return;
    }
    vec3 key      = normalize(vec3( 0.45,  0.80,  0.55));
    vec3 fill     = normalize(vec3(-0.55,  0.20, -0.30));
    vec3 n        = normalize(vNormalWorld);
    float kL      = max(dot(n,  key),  0.0);
    float fL      = max(dot(n,  fill), 0.0) * 0.35;
    vec3  shaded  = vColor * (0.22 + 0.78 * kL + fL);
    FragColor     = vec4(shaded, 1.0);
}
)";

struct Vertex {
    glm::vec3 pos;
    glm::vec3 normal;
    glm::vec3 color;
};

std::vector<Vertex> build_cube_vertices() {
    const glm::vec3 red   (0.90f, 0.28f, 0.28f);
    const glm::vec3 green (0.30f, 0.80f, 0.38f);
    const glm::vec3 blue  (0.26f, 0.46f, 0.95f);
    const glm::vec3 orange(0.95f, 0.65f, 0.18f);
    const glm::vec3 cyan  (0.22f, 0.78f, 0.88f);
    const glm::vec3 violet(0.72f, 0.42f, 0.88f);

    const float h = 0.5f;
    const glm::vec3 p[8] = {
        {-h, -h, -h}, { h, -h, -h}, { h,  h, -h}, {-h,  h, -h},
        {-h, -h,  h}, { h, -h,  h}, { h,  h,  h}, {-h,  h,  h},
    };

    std::vector<Vertex> v;
    v.reserve(36);

    auto face = [&](const glm::vec3& color, const glm::vec3& normal,
                    int a, int b, int c, int d) {
        auto push = [&](int idx) {
            v.push_back({p[idx], normal, color});
        };
        push(a); push(b); push(c);
        push(a); push(c); push(d);
    };

    face(red,    { 0,  0,  1}, 4, 5, 6, 7);
    face(orange, { 0,  0, -1}, 1, 0, 3, 2);
    face(green,  { 1,  0,  0}, 5, 1, 2, 6);
    face(cyan,   {-1,  0,  0}, 0, 4, 7, 3);
    face(blue,   { 0,  1,  0}, 3, 7, 6, 2);
    face(violet, { 0, -1,  0}, 0, 1, 5, 4);
    return v;
}

std::vector<Vertex> build_axis_vertices() {
    const float L = 0.9f;
    const glm::vec3 n{0.0f, 1.0f, 0.0f};  // unused for unlit pass
    return {
        {{0,0,0}, n, {1.00f, 0.22f, 0.22f}}, {{L,0,0}, n, {1.00f, 0.22f, 0.22f}},
        {{0,0,0}, n, {0.22f, 1.00f, 0.30f}}, {{0,L,0}, n, {0.22f, 1.00f, 0.30f}},
        {{0,0,0}, n, {0.30f, 0.55f, 1.00f}}, {{0,0,L}, n, {0.30f, 0.55f, 1.00f}},
    };
}

GLuint compile_shader(GLenum type, const char* src, std::string& err) {
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024]{};
        glGetShaderInfoLog(s, sizeof(log), nullptr, log);
        err = std::string("shader compile failed: ") + log;
        glDeleteShader(s);
        return 0;
    }
    return s;
}

void set_vertex_layout() {
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                          reinterpret_cast<void*>(offsetof(Vertex, pos)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                          reinterpret_cast<void*>(offsetof(Vertex, normal)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                          reinterpret_cast<void*>(offsetof(Vertex, color)));
}

void set_mesh_layout() {
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(MeshVertex),
                          reinterpret_cast<void*>(offsetof(MeshVertex, pos)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(MeshVertex),
                          reinterpret_cast<void*>(offsetof(MeshVertex, normal)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, sizeof(MeshVertex),
                          reinterpret_cast<void*>(offsetof(MeshVertex, color)));
}

}  // namespace

Renderer::Renderer()  = default;
Renderer::~Renderer() { shutdown(); }

bool Renderer::init(std::string& err) {
    if (!build_program(err)) return false;
    if (!build_cube()) { err = "cube buffer creation failed"; return false; }
    if (!build_axes()) { err = "axis buffer creation failed"; return false; }
    resize(800, 600);
    return build_framebuffer(err);
}

void Renderer::shutdown() {
    clear_model();
    if (cube_vbo_)  glDeleteBuffers(1, &cube_vbo_);
    if (cube_vao_)  glDeleteVertexArrays(1, &cube_vao_);
    if (axis_vbo_)  glDeleteBuffers(1, &axis_vbo_);
    if (axis_vao_)  glDeleteVertexArrays(1, &axis_vao_);
    if (program_)   glDeleteProgram(program_);
    if (depth_rbo_) glDeleteRenderbuffers(1, &depth_rbo_);
    if (color_tex_) glDeleteTextures(1, &color_tex_);
    if (fbo_)       glDeleteFramebuffers(1, &fbo_);
    program_ = cube_vbo_ = cube_vao_ = axis_vbo_ = axis_vao_ = 0;
    fbo_ = color_tex_ = depth_rbo_ = 0;
    width_ = height_ = 0;
}

bool Renderer::build_program(std::string& err) {
    GLuint vs = compile_shader(GL_VERTEX_SHADER, kVertexShader, err);
    if (!vs) return false;
    GLuint fs = compile_shader(GL_FRAGMENT_SHADER, kFragmentShader, err);
    if (!fs) { glDeleteShader(vs); return false; }

    program_ = glCreateProgram();
    glAttachShader(program_, vs);
    glAttachShader(program_, fs);
    glLinkProgram(program_);
    GLint ok = 0;
    glGetProgramiv(program_, GL_LINK_STATUS, &ok);
    glDeleteShader(vs);
    glDeleteShader(fs);
    if (!ok) {
        char log[1024]{};
        glGetProgramInfoLog(program_, sizeof(log), nullptr, log);
        err = std::string("program link failed: ") + log;
        glDeleteProgram(program_);
        program_ = 0;
        return false;
    }
    u_mvp_           = glGetUniformLocation(program_, "uMvp");
    u_normal_matrix_ = glGetUniformLocation(program_, "uNormalMatrix");
    u_unlit_         = glGetUniformLocation(program_, "uUnlit");
    return true;
}

bool Renderer::build_cube() {
    auto verts = build_cube_vertices();
    cube_vertex_count_ = static_cast<int>(verts.size());

    glGenVertexArrays(1, &cube_vao_);
    glGenBuffers(1, &cube_vbo_);
    glBindVertexArray(cube_vao_);
    glBindBuffer(GL_ARRAY_BUFFER, cube_vbo_);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(sizeof(Vertex) * verts.size()),
                 verts.data(), GL_STATIC_DRAW);
    set_vertex_layout();
    glBindVertexArray(0);
    return cube_vao_ != 0;
}

bool Renderer::build_axes() {
    auto verts = build_axis_vertices();
    axis_vertex_count_ = static_cast<int>(verts.size());

    glGenVertexArrays(1, &axis_vao_);
    glGenBuffers(1, &axis_vbo_);
    glBindVertexArray(axis_vao_);
    glBindBuffer(GL_ARRAY_BUFFER, axis_vbo_);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(sizeof(Vertex) * verts.size()),
                 verts.data(), GL_STATIC_DRAW);
    set_vertex_layout();
    glBindVertexArray(0);
    return axis_vao_ != 0;
}

bool Renderer::build_framebuffer(std::string& err) {
    glGenFramebuffers(1, &fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);

    glGenTextures(1, &color_tex_);
    glBindTexture(GL_TEXTURE_2D, color_tex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width_, height_, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                           GL_TEXTURE_2D, color_tex_, 0);

    glGenRenderbuffers(1, &depth_rbo_);
    glBindRenderbuffer(GL_RENDERBUFFER, depth_rbo_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width_, height_);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT,
                              GL_RENDERBUFFER, depth_rbo_);

    bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    if (!ok) err = "framebuffer incomplete";
    return ok;
}

void Renderer::resize(int width, int height) {
    if (width < 1)  width  = 1;
    if (height < 1) height = 1;
    if (width == width_ && height == height_) return;

    width_  = width;
    height_ = height;

    if (color_tex_) {
        glBindTexture(GL_TEXTURE_2D, color_tex_);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width_, height_, 0,
                     GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    }
    if (depth_rbo_) {
        glBindRenderbuffer(GL_RENDERBUFFER, depth_rbo_);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width_, height_);
    }
}

bool Renderer::load_model(const std::string& path, std::string& err) {
    LoadedModel mesh;
    if (!load_gltf_model(path, mesh, err)) return false;

    clear_model();

    glGenVertexArrays(1, &model_vao_);
    glGenBuffers(1, &model_vbo_);
    glGenBuffers(1, &model_ebo_);
    glBindVertexArray(model_vao_);

    glBindBuffer(GL_ARRAY_BUFFER, model_vbo_);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(sizeof(MeshVertex) * mesh.vertices.size()),
                 mesh.vertices.data(), GL_STATIC_DRAW);

    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, model_ebo_);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(sizeof(uint32_t) * mesh.indices.size()),
                 mesh.indices.data(), GL_STATIC_DRAW);

    set_mesh_layout();
    glBindVertexArray(0);

    model_index_count_ = static_cast<int>(mesh.indices.size());
    model_center_      = 0.5f * (mesh.boundsMin + mesh.boundsMax);
    glm::vec3 extent   = mesh.boundsMax - mesh.boundsMin;
    float     maxExt   = std::max({extent.x, extent.y, extent.z, 1e-6f});
    model_scale_       = 1.0f / maxExt;

    std::error_code ec;
    model_name_ = std::filesystem::path(path).filename().string();
    if (model_name_.empty()) model_name_ = path;
    (void)ec;
    return true;
}

void Renderer::clear_model() {
    if (model_ebo_) glDeleteBuffers(1, &model_ebo_);
    if (model_vbo_) glDeleteBuffers(1, &model_vbo_);
    if (model_vao_) glDeleteVertexArrays(1, &model_vao_);
    model_vao_ = model_vbo_ = model_ebo_ = 0;
    model_index_count_ = 0;
    model_center_ = glm::vec3(0.0f);
    model_scale_  = 1.0f;
    model_name_.clear();
}

unsigned int Renderer::render(const glm::quat& targetQuat, float dt) {
    // Frame-rate-independent exponential SLERP toward the target orientation.
    // alpha = 1 - exp(-dt/tau) gives a smooth approach that is independent of
    // frame rate. A 25ms tau at 60fps produces alpha≈0.49, which is very
    // responsive while still filtering out per-sample IMU jitter.
    const float alpha = (dt > 0.0f && smoothTau_ > 0.0f)
                        ? 1.0f - std::exp(-dt / smoothTau_)
                        : 1.0f;
    const glm::quat tgt = glm::normalize(targetQuat);
    // Ensure we take the shortest arc (dot < 0 means >180° apart).
    const glm::quat adjusted = (glm::dot(currentQuat_, tgt) < 0.0f) ? -tgt : tgt;
    currentQuat_ = glm::normalize(glm::slerp(currentQuat_, adjusted, alpha));

    glm::mat4 rot = glm::mat4_cast(currentQuat_);

    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glViewport(0, 0, width_, height_);
    glEnable(GL_DEPTH_TEST);
    glClearColor(clear_color_.r, clear_color_.g, clear_color_.b, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const float aspect = static_cast<float>(width_) / static_cast<float>(height_);
    glm::mat4 proj = glm::perspective(glm::radians(40.0f), aspect, 0.1f, 100.0f);
    glm::mat4 view = glm::lookAt(glm::vec3(2.4f, 1.8f, 3.2f),
                                 glm::vec3(0.0f),
                                 glm::vec3(0.0f, 1.0f, 0.0f));

    glUseProgram(program_);

    if (has_model()) {
        glm::mat4 model = rot *
                          glm::scale(glm::mat4(1.0f), glm::vec3(model_scale_)) *
                          glm::translate(glm::mat4(1.0f), -model_center_);
        glm::mat4 mvp   = proj * view * model;
        glm::mat3 nmx   = glm::transpose(glm::inverse(glm::mat3(model)));

        glUniformMatrix4fv(u_mvp_, 1, GL_FALSE, glm::value_ptr(mvp));
        glUniformMatrix3fv(u_normal_matrix_, 1, GL_FALSE, glm::value_ptr(nmx));
        glUniform1i(u_unlit_, 0);

        glBindVertexArray(model_vao_);
        glDrawElements(GL_TRIANGLES, model_index_count_, GL_UNSIGNED_INT, nullptr);
    } else {
        glm::mat4 mvp = proj * view * rot;
        glm::mat3 nmx = glm::transpose(glm::inverse(glm::mat3(rot)));
        glUniformMatrix4fv(u_mvp_, 1, GL_FALSE, glm::value_ptr(mvp));
        glUniformMatrix3fv(u_normal_matrix_, 1, GL_FALSE, glm::value_ptr(nmx));
        glUniform1i(u_unlit_, 0);

        glBindVertexArray(cube_vao_);
        glDrawArrays(GL_TRIANGLES, 0, cube_vertex_count_);
    }

    // Axis triad — unlit lines, slightly scaled down so they frame the object.
    glm::mat4 axisModel = rot * glm::scale(glm::mat4(1.0f), glm::vec3(0.85f));
    glm::mat4 axisMvp   = proj * view * axisModel;
    glm::mat3 axisNmx(1.0f);
    glUniformMatrix4fv(u_mvp_, 1, GL_FALSE, glm::value_ptr(axisMvp));
    glUniformMatrix3fv(u_normal_matrix_, 1, GL_FALSE, glm::value_ptr(axisNmx));
    glUniform1i(u_unlit_, 1);
    glLineWidth(2.5f);
    glBindVertexArray(axis_vao_);
    glDrawArrays(GL_LINES, 0, axis_vertex_count_);

    glBindVertexArray(0);
    glUseProgram(0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    return color_tex_;
}
