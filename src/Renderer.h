#pragma once

#include <string>

#include <glm/glm.hpp>

// Renders either the built-in cube or a user-loaded glTF/GLB mesh plus an
// RGB axis triad, writes the result into an offscreen FBO, and returns the
// color attachment id so the application can blit it into an ImGui image
// panel.
class Renderer {
public:
    Renderer();
    ~Renderer();

    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    bool init(std::string& err);
    void shutdown();

    void resize(int width, int height);

    // Load a .glb or .gltf and switch the viewport to render it. Call
    // clear_model() to return to the default cube.
    bool load_model(const std::string& path, std::string& err);
    void clear_model();
    bool has_model() const { return model_index_count_ > 0; }
    const std::string& model_name() const { return model_name_; }

    // Draw one frame using `eulerDeg` = (roll X, pitch Y, yaw Z) in degrees.
    unsigned int render(const glm::vec3& eulerDeg);

    int width()  const { return width_;  }
    int height() const { return height_; }

private:
    bool build_program(std::string& err);
    bool build_cube();
    bool build_axes();
    bool build_framebuffer(std::string& err);

    unsigned int program_        = 0;
    int          u_mvp_          = -1;
    int          u_normal_matrix_ = -1;
    int          u_unlit_        = -1;

    unsigned int cube_vao_ = 0;
    unsigned int cube_vbo_ = 0;
    int          cube_vertex_count_ = 0;

    unsigned int axis_vao_ = 0;
    unsigned int axis_vbo_ = 0;
    int          axis_vertex_count_ = 0;

    unsigned int model_vao_ = 0;
    unsigned int model_vbo_ = 0;
    unsigned int model_ebo_ = 0;
    int          model_index_count_ = 0;
    glm::vec3    model_center_{0.0f};
    float        model_scale_ = 1.0f;
    std::string  model_name_;

    unsigned int fbo_       = 0;
    unsigned int color_tex_ = 0;
    unsigned int depth_rbo_ = 0;
    int          width_  = 0;
    int          height_ = 0;
};
