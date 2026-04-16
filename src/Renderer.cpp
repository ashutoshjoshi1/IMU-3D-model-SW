#include "Renderer.h"

#include <glad/gl.h>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <string>
#include <vector>

namespace {

constexpr const char* kVertexShader = R"(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aColor;

uniform mat4 uMvp;

out vec3 vColor;
out vec3 vNormalWorld;

void main() {
    vColor = aColor;
    // For the cube we reuse the face color as a pseudo-normal hint.
    vNormalWorld = normalize(aPos);
    gl_Position = uMvp * vec4(aPos, 1.0);
}
)";

constexpr const char* kFragmentShader = R"(#version 330 core
in vec3 vColor;
in vec3 vNormalWorld;

uniform bool uUseVertexColor;

out vec4 FragColor;

void main() {
    vec3 lightDir = normalize(vec3(0.5, 0.8, 0.6));
    float lambert = max(dot(normalize(vNormalWorld), lightDir), 0.0);
    vec3 base = uUseVertexColor ? vColor : vec3(0.85);
    vec3 shaded = base * (0.35 + 0.65 * lambert);
    FragColor = vec4(shaded, 1.0);
}
)";

struct Vertex {
    float px, py, pz;
    float cr, cg, cb;
};

std::vector<Vertex> buildCubeVertices() {
    const glm::vec3 red   (0.90f, 0.25f, 0.25f);
    const glm::vec3 green (0.30f, 0.80f, 0.35f);
    const glm::vec3 blue  (0.25f, 0.45f, 0.95f);
    const glm::vec3 orange(0.95f, 0.65f, 0.15f);
    const glm::vec3 cyan  (0.20f, 0.75f, 0.85f);
    const glm::vec3 violet(0.70f, 0.40f, 0.85f);

    const float h = 0.5f;
    const glm::vec3 p[8] = {
        {-h, -h, -h}, { h, -h, -h}, { h,  h, -h}, {-h,  h, -h},
        {-h, -h,  h}, { h, -h,  h}, { h,  h,  h}, {-h,  h,  h},
    };

    auto face = [&](std::vector<Vertex>& out,
                    const glm::vec3& color,
                    int a, int b, int c, int d) {
        auto push = [&](int idx) {
            out.push_back({p[idx].x, p[idx].y, p[idx].z,
                           color.r,  color.g,  color.b});
        };
        push(a); push(b); push(c);
        push(a); push(c); push(d);
    };

    std::vector<Vertex> v;
    v.reserve(36);
    face(v, red,    4, 5, 6, 7);  // +Z
    face(v, orange, 1, 0, 3, 2);  // -Z
    face(v, green,  5, 1, 2, 6);  // +X
    face(v, cyan,   0, 4, 7, 3);  // -X
    face(v, blue,   3, 7, 6, 2);  // +Y
    face(v, violet, 0, 1, 5, 4);  // -Y
    return v;
}

std::vector<Vertex> buildAxisVertices() {
    const float L = 0.9f;
    return {
        {0,0,0, 1,0.2f,0.2f}, {L,0,0, 1,0.2f,0.2f},
        {0,0,0, 0.2f,1,0.2f}, {0,L,0, 0.2f,1,0.2f},
        {0,0,0, 0.3f,0.5f,1}, {0,0,L, 0.3f,0.5f,1},
    };
}

GLuint compileShader(GLenum type, const char* src, std::string& err) {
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

}  // namespace

Renderer::Renderer()  = default;
Renderer::~Renderer() { shutdown(); }

bool Renderer::init(std::string& err) {
    if (!buildProgram(err)) return false;
    if (!buildCube()) { err = "cube buffer creation failed"; return false; }
    if (!buildAxes()) { err = "axis buffer creation failed"; return false; }
    resize(800, 600);
    return buildFramebuffer(err);
}

void Renderer::shutdown() {
    if (cubeVbo_) glDeleteBuffers(1, &cubeVbo_);
    if (cubeVao_) glDeleteVertexArrays(1, &cubeVao_);
    if (axisVbo_) glDeleteBuffers(1, &axisVbo_);
    if (axisVao_) glDeleteVertexArrays(1, &axisVao_);
    if (program_) glDeleteProgram(program_);
    if (depthRbo_) glDeleteRenderbuffers(1, &depthRbo_);
    if (colorTex_) glDeleteTextures(1, &colorTex_);
    if (fbo_)      glDeleteFramebuffers(1, &fbo_);
    program_ = cubeVbo_ = cubeVao_ = axisVbo_ = axisVao_ = 0;
    fbo_ = colorTex_ = depthRbo_ = 0;
    width_ = height_ = 0;
}

bool Renderer::buildProgram(std::string& err) {
    GLuint vs = compileShader(GL_VERTEX_SHADER, kVertexShader, err);
    if (!vs) return false;
    GLuint fs = compileShader(GL_FRAGMENT_SHADER, kFragmentShader, err);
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
    uMvp_ = glGetUniformLocation(program_, "uMvp");
    uUseVertexColor_ = glGetUniformLocation(program_, "uUseVertexColor");
    return true;
}

static void setVertexLayout() {
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                          reinterpret_cast<void*>(0));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex),
                          reinterpret_cast<void*>(sizeof(float) * 3));
}

bool Renderer::buildCube() {
    auto verts = buildCubeVertices();
    cubeVertexCount_ = static_cast<int>(verts.size());

    glGenVertexArrays(1, &cubeVao_);
    glGenBuffers(1, &cubeVbo_);
    glBindVertexArray(cubeVao_);
    glBindBuffer(GL_ARRAY_BUFFER, cubeVbo_);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(sizeof(Vertex) * verts.size()),
                 verts.data(), GL_STATIC_DRAW);
    setVertexLayout();
    glBindVertexArray(0);
    return cubeVao_ != 0;
}

bool Renderer::buildAxes() {
    auto verts = buildAxisVertices();
    axisVertexCount_ = static_cast<int>(verts.size());

    glGenVertexArrays(1, &axisVao_);
    glGenBuffers(1, &axisVbo_);
    glBindVertexArray(axisVao_);
    glBindBuffer(GL_ARRAY_BUFFER, axisVbo_);
    glBufferData(GL_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(sizeof(Vertex) * verts.size()),
                 verts.data(), GL_STATIC_DRAW);
    setVertexLayout();
    glBindVertexArray(0);
    return axisVao_ != 0;
}

bool Renderer::buildFramebuffer(std::string& err) {
    glGenFramebuffers(1, &fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);

    glGenTextures(1, &colorTex_);
    glBindTexture(GL_TEXTURE_2D, colorTex_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width_, height_, 0,
                 GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
                           GL_TEXTURE_2D, colorTex_, 0);

    glGenRenderbuffers(1, &depthRbo_);
    glBindRenderbuffer(GL_RENDERBUFFER, depthRbo_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width_, height_);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT,
                              GL_RENDERBUFFER, depthRbo_);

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

    if (colorTex_) {
        glBindTexture(GL_TEXTURE_2D, colorTex_);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width_, height_, 0,
                     GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    }
    if (depthRbo_) {
        glBindRenderbuffer(GL_RENDERBUFFER, depthRbo_);
        glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width_, height_);
    }
}

unsigned int Renderer::render(const glm::vec3& eulerDeg) {
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glViewport(0, 0, width_, height_);
    glEnable(GL_DEPTH_TEST);
    glClearColor(0.07f, 0.08f, 0.11f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const float aspect = static_cast<float>(width_) / static_cast<float>(height_);
    glm::mat4 proj = glm::perspective(glm::radians(40.0f), aspect, 0.1f, 100.0f);
    glm::mat4 view = glm::lookAt(glm::vec3(2.4f, 1.8f, 3.2f),
                                 glm::vec3(0.0f),
                                 glm::vec3(0.0f, 1.0f, 0.0f));

    // JY901 reports Tait-Bryan angles (ZYX). Convert to a quaternion so gimbal
    // lock near ±90° pitch doesn't surprise the viewer.
    glm::quat q = glm::quat(glm::vec3(glm::radians(eulerDeg.x),
                                      glm::radians(eulerDeg.y),
                                      glm::radians(eulerDeg.z)));
    glm::mat4 model = glm::mat4_cast(q);
    glm::mat4 mvp   = proj * view * model;

    glUseProgram(program_);
    glUniformMatrix4fv(uMvp_, 1, GL_FALSE, glm::value_ptr(mvp));
    glUniform1i(uUseVertexColor_, 1);

    glBindVertexArray(cubeVao_);
    glDrawArrays(GL_TRIANGLES, 0, cubeVertexCount_);

    // Axes (drawn without depth write so they sit above the cube slightly).
    glm::mat4 axisMvp = proj * view * model * glm::scale(glm::mat4(1.0f), glm::vec3(0.85f));
    glUniformMatrix4fv(uMvp_, 1, GL_FALSE, glm::value_ptr(axisMvp));
    glLineWidth(2.5f);
    glBindVertexArray(axisVao_);
    glDrawArrays(GL_LINES, 0, axisVertexCount_);

    glBindVertexArray(0);
    glUseProgram(0);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    return colorTex_;
}
