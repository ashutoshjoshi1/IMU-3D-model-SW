#pragma once

#include <string>

#include <glm/glm.hpp>

// Renders a textured/shaded cube and an RGB axis triad inside an offscreen
// framebuffer. The application binds the resulting color texture into an
// ImGui image panel so the 3D view lives alongside the sensor dashboard.
class Renderer {
public:
    Renderer();
    ~Renderer();

    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    bool init(std::string& err);
    void shutdown();

    // Resize internal framebuffer if the target size changed.
    void resize(int width, int height);

    // Draw one frame using `eulerDeg` = (roll X, pitch Y, yaw Z) in degrees.
    // Returns the OpenGL texture id for the rendered color attachment.
    unsigned int render(const glm::vec3& eulerDeg);

    int width()  const { return width_;  }
    int height() const { return height_; }

private:
    bool buildProgram(std::string& err);
    bool buildCube();
    bool buildAxes();
    bool buildFramebuffer(std::string& err);

    unsigned int program_ = 0;
    int          uMvp_    = -1;
    int          uUseVertexColor_ = -1;

    unsigned int cubeVao_ = 0;
    unsigned int cubeVbo_ = 0;
    int          cubeVertexCount_ = 0;

    unsigned int axisVao_ = 0;
    unsigned int axisVbo_ = 0;
    int          axisVertexCount_ = 0;

    unsigned int fbo_      = 0;
    unsigned int colorTex_ = 0;
    unsigned int depthRbo_ = 0;
    int          width_  = 0;
    int          height_ = 0;
};
