#include <glad/gl.h>
#include <GLFW/glfw3.h>

#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <glm/glm.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <sstream>
#include <string>
#include <vector>

#include "IMUSensor.h"
#include "Renderer.h"
#include "SerialPort.h"

#ifdef IMU3D_HAVE_GEOCODER
#  include "Geocoder.h"
#endif

namespace {

constexpr int kInitialWidth  = 1280;
constexpr int kInitialHeight = 760;
constexpr int kDefaultBaud   = 9600;
constexpr int kBaudChoices[] = {9600, 19200, 38400, 57600, 115200, 230400};
constexpr int kBaudCount     = sizeof(kBaudChoices) / sizeof(kBaudChoices[0]);

std::string defaultCsvPath() {
    std::time_t t = std::time(nullptr);
    std::tm tm_{};
#ifdef _WIN32
    localtime_s(&tm_, &t);
#else
    localtime_r(&t, &tm_);
#endif
    char buf[64];
    std::strftime(buf, sizeof(buf), "imu_%Y%m%d_%H%M%S.csv", &tm_);
    return buf;
}

void glfwErrorCallback(int err, const char* desc) {
    std::fprintf(stderr, "GLFW error %d: %s\n", err, desc);
}

void applyDarkTheme() {
    ImGuiStyle& s = ImGui::GetStyle();
    s.WindowRounding    = 6.0f;
    s.FrameRounding     = 4.0f;
    s.GrabRounding      = 4.0f;
    s.ScrollbarRounding = 4.0f;
    s.FramePadding      = ImVec2(8, 5);
    s.ItemSpacing       = ImVec2(10, 8);
    s.WindowPadding     = ImVec2(12, 12);

    ImVec4* c = s.Colors;
    c[ImGuiCol_WindowBg]        = ImVec4(0.09f, 0.10f, 0.13f, 1.00f);
    c[ImGuiCol_FrameBg]         = ImVec4(0.16f, 0.17f, 0.22f, 1.00f);
    c[ImGuiCol_FrameBgHovered]  = ImVec4(0.22f, 0.24f, 0.31f, 1.00f);
    c[ImGuiCol_FrameBgActive]   = ImVec4(0.28f, 0.30f, 0.38f, 1.00f);
    c[ImGuiCol_TitleBg]         = ImVec4(0.12f, 0.14f, 0.18f, 1.00f);
    c[ImGuiCol_TitleBgActive]   = ImVec4(0.18f, 0.22f, 0.32f, 1.00f);
    c[ImGuiCol_Button]          = ImVec4(0.22f, 0.45f, 0.78f, 1.00f);
    c[ImGuiCol_ButtonHovered]   = ImVec4(0.28f, 0.55f, 0.90f, 1.00f);
    c[ImGuiCol_ButtonActive]    = ImVec4(0.18f, 0.38f, 0.70f, 1.00f);
    c[ImGuiCol_Header]          = ImVec4(0.22f, 0.45f, 0.78f, 0.55f);
    c[ImGuiCol_HeaderHovered]   = ImVec4(0.28f, 0.55f, 0.90f, 0.70f);
    c[ImGuiCol_HeaderActive]    = ImVec4(0.18f, 0.38f, 0.70f, 0.85f);
    c[ImGuiCol_CheckMark]       = ImVec4(0.45f, 0.75f, 0.95f, 1.00f);
    c[ImGuiCol_SliderGrab]      = ImVec4(0.45f, 0.75f, 0.95f, 1.00f);
    c[ImGuiCol_SliderGrabActive]= ImVec4(0.60f, 0.85f, 1.00f, 1.00f);
    c[ImGuiCol_Separator]       = ImVec4(0.20f, 0.22f, 0.28f, 1.00f);
}

struct AppState {
    IMUSensor sensor;
    Renderer  renderer;

    std::vector<std::string> ports;
    int  selectedPort = -1;
    int  selectedBaud = 0;  // index into kBaudChoices
    std::string status = "Disconnected";
    std::string lastError;
    std::string recordPath;

    uint64_t lastFrameCount = 0;
    double   lastFrameTime  = 0.0;
    double   framesPerSec   = 0.0;

    glm::vec3 latestEuler{0.0f};

#ifdef IMU3D_HAVE_GEOCODER
    Geocoder    geocoder;
    std::string geoStatus = "No lookup yet";
#endif
};

void refreshPorts(AppState& app) {
    app.ports = SerialPort::enumeratePorts();
    if (app.ports.empty()) {
        app.selectedPort = -1;
    } else if (app.selectedPort < 0 ||
               app.selectedPort >= static_cast<int>(app.ports.size())) {
        app.selectedPort = 0;
    }
}

void drawConnectionPanel(AppState& app) {
    ImGui::TextUnformatted("Serial connection");
    ImGui::Separator();

    if (ImGui::Button("Scan ports")) refreshPorts(app);
    ImGui::SameLine();
    ImGui::TextDisabled("%zu port(s)", app.ports.size());

    const char* preview = (app.selectedPort >= 0 &&
                           app.selectedPort < static_cast<int>(app.ports.size()))
                              ? app.ports[app.selectedPort].c_str()
                              : "(none)";
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo("##port", preview)) {
        for (int i = 0; i < static_cast<int>(app.ports.size()); ++i) {
            bool selected = (app.selectedPort == i);
            if (ImGui::Selectable(app.ports[i].c_str(), selected)) {
                app.selectedPort = i;
            }
            if (selected) ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }

    ImGui::Text("Baud");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo("##baud", std::to_string(kBaudChoices[app.selectedBaud]).c_str())) {
        for (int i = 0; i < kBaudCount; ++i) {
            bool selected = (app.selectedBaud == i);
            if (ImGui::Selectable(std::to_string(kBaudChoices[i]).c_str(), selected)) {
                app.selectedBaud = i;
            }
        }
        ImGui::EndCombo();
    }

    const bool open = app.sensor.isOpen();
    if (!open) {
        const bool canConnect = app.selectedPort >= 0;
        if (!canConnect) ImGui::BeginDisabled();
        if (ImGui::Button("Connect", ImVec2(-FLT_MIN, 0))) {
            std::string err;
            if (app.sensor.open(app.ports[app.selectedPort],
                                kBaudChoices[app.selectedBaud], err)) {
                app.status = "Connected: " + app.ports[app.selectedPort];
                app.lastError.clear();
            } else {
                app.status = "Disconnected";
                app.lastError = err;
            }
        }
        if (!canConnect) ImGui::EndDisabled();
    } else {
        if (ImGui::Button("Disconnect", ImVec2(-FLT_MIN, 0))) {
            app.sensor.close();
            app.status = "Disconnected";
        }
    }

    ImGui::TextColored(open ? ImVec4(0.4f, 0.85f, 0.45f, 1.0f)
                            : ImVec4(0.85f, 0.55f, 0.35f, 1.0f),
                       "%s", app.status.c_str());
    if (!app.lastError.empty()) {
        ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                           "%s", app.lastError.c_str());
    }
}

void drawRecordingPanel(AppState& app) {
    ImGui::TextUnformatted("Recording");
    ImGui::Separator();
    const bool rec = app.sensor.recording();
    if (!rec) {
        if (ImGui::Button("Start recording", ImVec2(-FLT_MIN, 0))) {
            std::string path = defaultCsvPath();
            std::string err;
            if (app.sensor.startRecording(path, err)) {
                app.recordPath = path;
            } else {
                app.lastError = err;
            }
        }
    } else {
        if (ImGui::Button("Stop recording", ImVec2(-FLT_MIN, 0))) {
            app.sensor.stopRecording();
        }
    }
    if (rec) {
        ImGui::Text("File: %s", app.recordPath.c_str());
        ImGui::Text("Samples written: %llu",
                    static_cast<unsigned long long>(app.sensor.sampleCount()));
    } else if (!app.recordPath.empty()) {
        ImGui::TextDisabled("Last file: %s", app.recordPath.c_str());
    }
}

void drawStatsPanel(AppState& app) {
    ImGui::TextUnformatted("Link stats");
    ImGui::Separator();
    ImGui::Text("Bytes:  %llu",
                static_cast<unsigned long long>(app.sensor.rawByteCount()));
    ImGui::Text("Frames: %llu",
                static_cast<unsigned long long>(app.sensor.frameCount()));
    ImGui::Text("Rate:   %.1f frames/s", app.framesPerSec);
}

void drawSensorPanel(const IMUSensor::Snapshot& s) {
    ImGui::TextUnformatted("Sensor readings");
    ImGui::Separator();

    auto axisRow = [](const char* label, float x, float y, float z, const char* unit) {
        ImGui::Text("%-8s", label);
        ImGui::SameLine();
        ImGui::Text("X=% 8.3f  Y=% 8.3f  Z=% 8.3f %s", x, y, z, unit);
    };

    if (s.hasAngle)
        axisRow("Angle",  s.angX, s.angY, s.angZ, "deg");
    else
        ImGui::TextDisabled("Angle    (no data)");

    if (s.hasAcc)
        axisRow("Accel",  s.accX, s.accY, s.accZ, "g");
    else
        ImGui::TextDisabled("Accel    (no data)");

    if (s.hasGyro)
        axisRow("Gyro",   s.gyroX, s.gyroY, s.gyroZ, "dps");
    else
        ImGui::TextDisabled("Gyro     (no data)");

    if (s.hasMag)
        axisRow("Mag",    s.magX, s.magY, s.magZ, "raw");
    else
        ImGui::TextDisabled("Mag      (no data)");

    if (s.hasAcc || s.hasGyro)
        ImGui::Text("Temp     % .2f C", s.temp);
}

void drawGpsPanel(const IMUSensor::Snapshot& s) {
    ImGui::TextUnformatted("GPS");
    ImGui::Separator();

    if (s.hasLocation) {
        ImGui::Text("Lat: % .7f°", s.latitude);
        ImGui::Text("Lon: % .7f°", s.longitude);
    } else {
        ImGui::TextDisabled("Position (no fix yet)");
    }

    if (s.hasMotion) {
        ImGui::Text("Altitude    % .1f m",    s.altitude);
        ImGui::Text("Course      % .1f°",     s.course);
        ImGui::Text("Ground spd  % .2f km/h", s.groundSpeed);
    } else {
        ImGui::TextDisabled("Altitude / course / speed (no data)");
    }

    if (s.hasFix) {
        ImGui::Text("Satellites  %d", s.satellites);
        ImGui::Text("HDOP %.2f   VDOP %.2f   PDOP %.2f",
                    s.hdop, s.vdop, s.pdop);
    } else {
        ImGui::TextDisabled("Satellites / DOPs (no data)");
    }
}

void drawLocationPanel(AppState& app) {
    ImGui::TextUnformatted("Location");
    ImGui::Separator();
#ifdef IMU3D_HAVE_GEOCODER
    auto snap = app.sensor.latest();
    const bool coordsLook  = snap.hasLocation &&
                             (snap.latitude != 0.0 || snap.longitude != 0.0) &&
                             snap.latitude  >= -90.0  && snap.latitude  <= 90.0 &&
                             snap.longitude >= -180.0 && snap.longitude <= 180.0;
    const bool fixLooksGood = !snap.hasFix || snap.satellites >= 3;
    const bool canLookup = coordsLook && fixLooksGood && !app.geocoder.inFlight();

    if (snap.hasLocation && !coordsLook) {
        ImGui::TextColored(ImVec4(1, 0.6f, 0.3f, 1),
                           "Coordinates out of range — waiting for valid fix.");
    } else if (snap.hasFix && !fixLooksGood) {
        ImGui::TextColored(ImVec4(1, 0.6f, 0.3f, 1),
                           "Only %d satellite(s) — need >= 3 for a fix.",
                           snap.satellites);
    }

    if (!canLookup) ImGui::BeginDisabled();
    if (ImGui::Button("Lookup address", ImVec2(-FLT_MIN, 0))) {
        app.geocoder.requestLookup(snap.latitude, snap.longitude);
        app.geoStatus = "Looking up...";
    }
    if (!canLookup) ImGui::EndDisabled();

    if (app.geocoder.inFlight()) {
        ImGui::TextDisabled("Querying OpenStreetMap...");
        return;
    }

    auto r = app.geocoder.lastResult();
    if (!r.ok && r.error.empty() && r.display.empty()) {
        ImGui::TextDisabled("%s", app.geoStatus.c_str());
        return;
    }
    if (!r.ok) {
        ImGui::TextColored(ImVec4(1, 0.5f, 0.5f, 1), "Error: %s",
                           r.error.c_str());
        return;
    }
    if (!r.road.empty())    ImGui::Text("Street:  %s", r.road.c_str());
    if (!r.city.empty())    ImGui::Text("City:    %s", r.city.c_str());
    if (!r.state.empty())   ImGui::Text("State:   %s", r.state.c_str());
    if (!r.country.empty()) ImGui::Text("Country: %s", r.country.c_str());
    if (!r.display.empty()) {
        ImGui::Spacing();
        ImGui::TextWrapped("%s", r.display.c_str());
    }
#else
    ImGui::TextDisabled("Build with libcurl for reverse geocoding.");
#endif
}

void drawOrientationPanel(AppState& app) {
    ImGui::TextUnformatted("Orientation");
    ImGui::Separator();
    if (ImGui::Button("Zero orientation", ImVec2(-FLT_MIN, 0))) {
        app.sensor.zeroAngles();
    }
    float ox, oy, oz;
    app.sensor.getAngleOffsets(ox, oy, oz);
    ImGui::TextDisabled("Offsets: %.1f  %.1f  %.1f", ox, oy, oz);
}

}  // namespace

int main() {
    glfwSetErrorCallback(glfwErrorCallback);
    if (!glfwInit()) {
        std::fprintf(stderr, "Failed to initialize GLFW\n");
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);

    GLFWwindow* window = glfwCreateWindow(kInitialWidth, kInitialHeight,
                                          "IMU 3D Viewer", nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "Failed to create window\n");
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    if (!gladLoadGL(glfwGetProcAddress)) {
        std::fprintf(stderr, "Failed to load OpenGL\n");
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    applyDarkTheme();

    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330 core");

    AppState app;
    refreshPorts(app);
    for (int i = 0; i < kBaudCount; ++i) {
        if (kBaudChoices[i] == kDefaultBaud) { app.selectedBaud = i; break; }
    }

    std::string rendererErr;
    if (!app.renderer.init(rendererErr)) {
        std::fprintf(stderr, "Renderer init failed: %s\n", rendererErr.c_str());
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    app.lastFrameTime = glfwGetTime();

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();

        // Rolling frame-rate metric for the stats panel.
        double now = glfwGetTime();
        uint64_t fc = app.sensor.frameCount();
        double dt = now - app.lastFrameTime;
        if (dt >= 0.5) {
            app.framesPerSec = static_cast<double>(fc - app.lastFrameCount) / dt;
            app.lastFrameCount = fc;
            app.lastFrameTime  = now;
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(vp->WorkPos);
        ImGui::SetNextWindowSize(vp->WorkSize);
        ImGui::Begin("root", nullptr,
                     ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoMove     | ImGuiWindowFlags_NoCollapse |
                     ImGuiWindowFlags_NoBringToFrontOnFocus);

        const float sidebarWidth = 380.0f;
        ImGui::BeginChild("sidebar", ImVec2(sidebarWidth, 0), true);
        drawConnectionPanel(app);
        ImGui::Dummy(ImVec2(0, 6));
        drawStatsPanel(app);
        ImGui::Dummy(ImVec2(0, 6));
        drawOrientationPanel(app);
        ImGui::Dummy(ImVec2(0, 6));
        drawRecordingPanel(app);
        ImGui::Dummy(ImVec2(0, 6));
        drawSensorPanel(app.sensor.latest());
        ImGui::Dummy(ImVec2(0, 6));
        drawGpsPanel(app.sensor.latest());
        ImGui::Dummy(ImVec2(0, 6));
        drawLocationPanel(app);
        ImGui::EndChild();

        ImGui::SameLine();

        ImGui::BeginChild("viewport", ImVec2(0, 0), true);
        ImVec2 avail = ImGui::GetContentRegionAvail();
        int vw = static_cast<int>(avail.x);
        int vh = static_cast<int>(avail.y);
        if (vw > 1 && vh > 1) {
            app.renderer.resize(vw, vh);

            auto snap = app.sensor.latest();
            float ox, oy, oz;
            app.sensor.getAngleOffsets(ox, oy, oz);
            app.latestEuler = glm::vec3(snap.angX - ox,
                                        snap.angY - oy,
                                        snap.angZ - oz);

            unsigned int tex = app.renderer.render(app.latestEuler);
            // Flip V so the framebuffer renders right-side up inside ImGui.
            ImGui::Image((ImTextureID)(intptr_t)tex,
                         ImVec2(static_cast<float>(vw), static_cast<float>(vh)),
                         ImVec2(0, 1), ImVec2(1, 0));
        }
        ImGui::EndChild();

        ImGui::End();

        ImGui::Render();
        int fbw, fbh;
        glfwGetFramebufferSize(window, &fbw, &fbh);
        glViewport(0, 0, fbw, fbh);
        glClearColor(0.05f, 0.06f, 0.08f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window);
    }

    app.sensor.close();
    app.renderer.shutdown();
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
