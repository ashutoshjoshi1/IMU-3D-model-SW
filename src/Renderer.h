#pragma once

#include <string>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

// Renders either the built-in cube or a user-loaded glTF/GLB mesh plus an
// RGB axis triad, writes the result into an offscreen FBO, and returns the
// color attachment id so the application can blit it into an ImGui image
// panel.
//
// Smooth motion: the renderer tracks a `currentQuat_` and exponentially
// SLERPs toward the caller-supplied target quaternion each frame using a
// configurable time constant (`smoothTau_`). This makes motion frame-rate
// independent and eliminates per-sample jitter from the IMU reader thread.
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

    // Draw one frame. `targetQuat` is the desired orientation quaternion;
    // `dt` is the elapsed seconds since the last call. The renderer SLERPs
    // its internal pose toward the target so motion stays smooth even when
    // sensor updates arrive at a different rate than the render loop.
    unsigned int render(const glm::quat& targetQuat, float dt);

    // Smoothing time constant in seconds. Smaller = faster / less smooth.
    // 0.02s is a good default for head-tracking; 0.05s for device display.
    void  set_smooth_tau(float seconds) { smoothTau_ = std::max(0.005f, seconds); }
    float smooth_tau()  const { return smoothTau_; }

    // Snap the internal quaternion to identity (useful after zeroing angles).
    void reset_orientation() { currentQuat_ = glm::quat(1.0f, 0.0f, 0.0f, 0.0f); }

    // Viewport background (linear 0..1 RGB). Set from the UI theme.
    void set_clear_color(const glm::vec3& rgb) { clear_color_ = rgb; }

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

    // Smoothed orientation state. SLERPed toward the caller's target each frame.
    glm::quat    currentQuat_{1.0f, 0.0f, 0.0f, 0.0f};
    float        smoothTau_ = 0.025f; // seconds — exponential time constant
    glm::vec3    clear_color_{0.07f, 0.08f, 0.11f};

    unsigned int fbo_       = 0;
    unsigned int color_tex_ = 0;
    unsigned int depth_rbo_ = 0;
    int          width_  = 0;
    int          height_ = 0;
};
