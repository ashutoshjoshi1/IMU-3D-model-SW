#include <glad/gl.h>
#include <GLFW/glfw3.h>

#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "Compass.h"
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

// Preferred models tried in order when the app boots. The first file that
// exists is auto-loaded so the viewport opens on the assembly instead of the
// placeholder cube.
const char* kDefaultModelCandidates[] = {
    "1s_assembly_decoded.glb",
    "1s_assembly.gltf",
    "sun_tracker.glb",
};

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

// Converts WitMotion Euler angles to an OpenGL quaternion with correct
// coordinate-system mapping.
//
// WitMotion uses a Z-up right-handed frame:
//   angZ = yaw   (rotation around gravity / UP axis   = WitMotion +Z)
//   angY = pitch (rotation around forward axis         = WitMotion +Y)
//   angX = roll  (rotation around right axis           = WitMotion +X)
//
// OpenGL uses a Y-up right-handed frame:
//   +Y = up,  +X = right,  −Z = into screen (forward)
//
// Mapping:  WitMotion Z(up)      → OpenGL  Y  (yaw  drives vertical-axis turn)
//           WitMotion Y(forward) → OpenGL −Z  (pitch drives forward-tilt)
//           WitMotion X(right)   → OpenGL  X  (roll  unchanged)
//
// `invertRoll/Pitch/Yaw` flip individual axes for head sensor mounts where
// the IMU is physically oriented differently from the default.
inline glm::quat witMotionQuat(float angX, float angY, float angZ,
                               bool invertRoll  = false,
                               bool invertPitch = false,
                               bool invertYaw   = false) {
    const float rx = (invertRoll  ? -angX : angX);
    const float ry = (invertPitch ? -angY : angY);
    const float rz = (invertYaw   ? -angZ : angZ);

    // Extrinsic order: yaw first, then pitch, then roll (matches WitMotion ZYX).
    const glm::quat qYaw   = glm::angleAxis(glm::radians( rz), glm::vec3( 0,  1,  0)); // angZ → Y
    const glm::quat qPitch = glm::angleAxis(glm::radians(-ry), glm::vec3( 0,  0,  1)); // angY → −Z
    const glm::quat qRoll  = glm::angleAxis(glm::radians( rx), glm::vec3( 1,  0,  0)); // angX → X
    return glm::normalize(qYaw * qPitch * qRoll);
}

struct HeadSensorCfg {
    bool enabled     = false; // toggle head-tracking mode
    bool invertRoll  = false; // flip roll if IMU mounted sideways
    bool invertPitch = false; // flip pitch if IMU mounted upside-down
    bool invertYaw   = false; // flip yaw if IMU faces opposite direction
    float smoothTau  = 0.020f; // tighter (faster) smoothing for head tracking
};

struct AppState {
    IMUSensor sensor;
    Renderer  renderer;
    Compass   compass;

    std::vector<std::string> ports;
    int  selectedPort = -1;
    int  selectedBaud = 0;  // index into kBaudChoices
    std::string status = "Disconnected";
    std::string lastError;
    std::string recordPath;

    uint64_t lastFrameCount  = 0;
    double   lastFrameTime   = 0.0;
    double   lastRenderTime  = 0.0; // used for SLERP dt
    double   framesPerSec    = 0.0;

    glm::vec3 latestEuler{0.0f};
    glm::quat targetQuat{1.0f, 0.0f, 0.0f, 0.0f};

    HeadSensorCfg headCfg;

    // Model loading — the path input is on the UI thread, but drag-and-drop
    // arrives via a GLFW callback, so protect the pending slot with a mutex.
    char       modelPathInput[512] = "";
    std::mutex pendingModelMutex;
    std::string pendingModelPath;
    std::string modelError;

#ifdef IMU3D_HAVE_GEOCODER
    Geocoder    geocoder;
    std::string geoStatus = "No lookup yet";
#endif
};

void queueModelLoad(AppState& app, const std::string& path) {
    std::lock_guard<std::mutex> lock(app.pendingModelMutex);
    app.pendingModelPath = path;
}

// Return the first existing default model path, or empty. Searches the
// current working directory and the executable directory so the default
// load works both from an IDE run and from a packaged binary.
std::string findDefaultModel(const std::filesystem::path& exeDir) {
    namespace fs = std::filesystem;
    std::error_code ec;
    std::vector<fs::path> roots;
    roots.push_back(fs::current_path(ec));
    if (!exeDir.empty()) {
        roots.push_back(exeDir);
        roots.push_back(exeDir.parent_path());
    }
    for (const auto& root : roots) {
        if (root.empty()) continue;
        for (const char* name : kDefaultModelCandidates) {
            fs::path p = root / name;
            if (fs::exists(p, ec) && !ec) return p.string();
        }
    }
    return {};
}

void drainPendingModel(AppState& app) {
    std::string path;
    {
        std::lock_guard<std::mutex> lock(app.pendingModelMutex);
        if (app.pendingModelPath.empty()) return;
        path = std::move(app.pendingModelPath);
        app.pendingModelPath.clear();
    }
    std::string err;
    if (app.renderer.load_model(path, err)) {
        app.modelError.clear();
        std::snprintf(app.modelPathInput, sizeof(app.modelPathInput),
                      "%s", path.c_str());
    } else {
        app.modelError = err.empty() ? "failed to load model" : err;
    }
}

void glfwDropCallback(GLFWwindow* win, int count, const char** paths) {
    auto* app = static_cast<AppState*>(glfwGetWindowUserPointer(win));
    if (!app || count < 1 || !paths) return;
    queueModelLoad(*app, paths[0]);
}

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

void drawModelPanel(AppState& app) {
    ImGui::TextUnformatted("3D model");
    ImGui::Separator();

    if (app.renderer.has_model()) {
        ImGui::Text("Loaded: %s", app.renderer.model_name().c_str());
    } else {
        ImGui::TextDisabled("Showing default cube");
    }

    ImGui::SetNextItemWidth(-FLT_MIN);
    bool submitted = ImGui::InputTextWithHint(
        "##modelpath", "Path to .glb or .gltf",
        app.modelPathInput, IM_ARRAYSIZE(app.modelPathInput),
        ImGuiInputTextFlags_EnterReturnsTrue);

    if (ImGui::Button("Load", ImVec2(-FLT_MIN, 0)) || submitted) {
        if (app.modelPathInput[0] != '\0') {
            queueModelLoad(app, app.modelPathInput);
        }
    }
    if (app.renderer.has_model()) {
        if (ImGui::Button("Reset to cube", ImVec2(-FLT_MIN, 0))) {
            app.renderer.clear_model();
            app.modelError.clear();
        }
    }

    if (!app.modelError.empty()) {
        ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.45f, 1.0f),
                           "%s", app.modelError.c_str());
    } else {
        ImGui::TextDisabled("Tip: drag a .glb onto the window.");
    }
}

void drawOrientationPanel(AppState& app) {
    ImGui::TextUnformatted("Orientation");
    ImGui::Separator();

    if (ImGui::Button("Zero orientation", ImVec2(-FLT_MIN, 0))) {
        app.sensor.zeroAngles();
        app.renderer.reset_orientation();
    }
    float ox, oy, oz;
    app.sensor.getAngleOffsets(ox, oy, oz);
    ImGui::TextDisabled("Offsets: %.1f  %.1f  %.1f", ox, oy, oz);

    ImGui::Spacing();
    ImGui::Separator();
    ImGui::TextUnformatted("Smoothing");

    float tau = app.renderer.smooth_tau();
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##tau", &tau, 0.005f, 0.150f, "Tau: %.3fs")) {
        app.renderer.set_smooth_tau(tau);
    }
    ImGui::TextDisabled("Lower = faster response. 0.02s for head, 0.05s for device.");

    ImGui::Spacing();
    ImGui::Separator();

    HeadSensorCfg& h = app.headCfg;
    bool changed = false;
    changed |= ImGui::Checkbox("Head Sensor Mode (Pandora)", &h.enabled);
    if (h.enabled) {
        ImGui::TextColored(ImVec4(0.4f, 0.85f, 0.95f, 1.0f),
                           "Head tracking active");
        ImGui::TextDisabled("Flip axes if model moves opposite to your head:");
        changed |= ImGui::Checkbox("Invert Roll  (tilt)", &h.invertRoll);
        changed |= ImGui::Checkbox("Invert Pitch (nod)",  &h.invertPitch);
        changed |= ImGui::Checkbox("Invert Yaw   (turn)", &h.invertYaw);

        if (changed) {
            // Apply tighter smoothing when head mode is activated.
            app.renderer.set_smooth_tau(0.020f);
        }
    }
}

void drawCompassRose(float heading, float diameter) {
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const float  pad    = 8.0f;
    const float  radius = (diameter - 2.0f * pad) * 0.5f;
    const ImVec2 center(origin.x + diameter * 0.5f,
                        origin.y + diameter * 0.5f);

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImU32 bg        = IM_COL32(24, 28, 36, 255);
    const ImU32 ring      = IM_COL32(130, 150, 180, 255);
    const ImU32 tickMajor = IM_COL32(200, 210, 230, 255);
    const ImU32 tickMinor = IM_COL32(110, 120, 140, 255);
    const ImU32 textCol   = IM_COL32(235, 240, 250, 255);
    const ImU32 needleN   = IM_COL32(230,  80,  80, 255);
    const ImU32 needleS   = IM_COL32(210, 215, 225, 255);
    const ImU32 pointer   = IM_COL32(255, 200,  80, 255);

    dl->AddCircleFilled(center, radius + 2.0f, bg, 64);
    dl->AddCircle(center, radius, ring, 64, 1.5f);

    const float headingRad = heading * 3.14159265358979f / 180.0f;

    // Ticks every 15°; cardinals labelled.
    for (int i = 0; i < 24; ++i) {
        const float angleDeg = static_cast<float>(i) * 15.0f;
        const float a = (angleDeg - heading) * 3.14159265358979f / 180.0f
                      - 3.14159265358979f * 0.5f;  // 0° at top
        const float ca = std::cos(a), sa = std::sin(a);
        const bool major = (i % 6) == 0;  // N/E/S/W
        const float inner = radius * (major ? 0.82f : 0.90f);
        const float outer = radius * 0.98f;
        ImVec2 p0(center.x + ca * inner, center.y + sa * inner);
        ImVec2 p1(center.x + ca * outer, center.y + sa * outer);
        dl->AddLine(p0, p1, major ? tickMajor : tickMinor, major ? 2.0f : 1.0f);

        if (major) {
            static const char* kLabels[4] = {"N", "E", "S", "W"};
            const char* lbl = kLabels[(i / 6) & 3];
            const float labR = radius * 0.68f;
            ImVec2 lp(center.x + ca * labR, center.y + sa * labR);
            ImVec2 ts = ImGui::CalcTextSize(lbl);
            dl->AddText(ImVec2(lp.x - ts.x * 0.5f, lp.y - ts.y * 0.5f),
                        (i == 0) ? needleN : textCol, lbl);
        }
    }

    // Rotating needle points toward the current heading (i.e. toward N of the
    // world, which sits at angle -heading relative to screen).
    const float a = -headingRad - 3.14159265358979f * 0.5f;
    const float ca = std::cos(a), sa = std::sin(a);
    const ImVec2 tipN (center.x + ca * radius * 0.60f,
                       center.y + sa * radius * 0.60f);
    const ImVec2 tipS (center.x - ca * radius * 0.60f,
                       center.y - sa * radius * 0.60f);
    const ImVec2 sideL(center.x + (-sa) * radius * 0.10f,
                       center.y + ( ca) * radius * 0.10f);
    const ImVec2 sideR(center.x - (-sa) * radius * 0.10f,
                       center.y - ( ca) * radius * 0.10f);
    dl->AddTriangleFilled(tipN, sideL, sideR, needleN);
    dl->AddTriangleFilled(tipS, sideL, sideR, needleS);
    dl->AddCircleFilled(center, radius * 0.06f, IM_COL32(40, 44, 54, 255), 20);

    // Fixed pointer at top showing which way the device is facing.
    ImVec2 pTop(center.x, center.y - radius - 4.0f);
    ImVec2 pL  (center.x - 6.0f, center.y - radius + 8.0f);
    ImVec2 pR  (center.x + 6.0f, center.y - radius + 8.0f);
    dl->AddTriangleFilled(pTop, pL, pR, pointer);

    ImGui::Dummy(ImVec2(diameter, diameter));
}

void drawCompassPanel(AppState& app) {
    ImGui::TextUnformatted("Compass");
    ImGui::Separator();

    auto snap = app.sensor.latest();
    app.compass.update(snap);

    const bool ready = app.compass.has_reading();
    const float heading = ready ? app.compass.heading() : 0.0f;

    if (ready) {
        ImGui::PushFont(nullptr);
        ImGui::Text("%6.2f°  %s", heading, app.compass.cardinal());
        ImGui::PopFont();
    } else {
        ImGui::TextDisabled("(waiting for magnetometer / angle data)");
    }

    drawCompassRose(heading, 220.0f);

    // Source selector.
    int srcIdx = app.compass.source() == Compass::Source::Magnetometer ? 0 : 1;
    const char* kSources[2] = {
        "Magnetometer (tilt-comp)",
        "IMU yaw (fused)",
    };
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo("##compassSource", kSources[srcIdx])) {
        for (int i = 0; i < 2; ++i) {
            bool selected = (srcIdx == i);
            if (ImGui::Selectable(kSources[i], selected)) {
                app.compass.set_source(i == 0 ? Compass::Source::Magnetometer
                                              : Compass::Source::ImuYaw);
            }
        }
        ImGui::EndCombo();
    }

    // Declination control.
    float decl = app.compass.declination();
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::DragFloat("##declination", &decl, 0.05f, -30.0f, 30.0f,
                         "Declination: %.2f° (+E / -W)")) {
        app.compass.set_declination(decl);
    }

    // Smoothing control.
    float sm = app.compass.smoothing();
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##smoothing", &sm, 0.02f, 1.0f,
                           "Smoothing α: %.2f")) {
        app.compass.set_smoothing(sm);
    }

    // Calibration.
    const bool calibrating = app.compass.calibrating();
    if (!calibrating) {
        if (ImGui::Button("Start calibration", ImVec2(-FLT_MIN, 0))) {
            app.compass.start_calibration();
        }
    } else {
        if (ImGui::Button("Stop calibration", ImVec2(-FLT_MIN, 0))) {
            app.compass.stop_calibration();
        }
    }

    if (calibrating) {
        glm::vec3 ext = app.compass.extent();
        ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1),
                           "Rotate the sensor through all 3 axes in a "
                           "figure-8 — %d samples collected",
                           app.compass.calibration_samples());
        ImGui::TextDisabled("Spread  X=%.1f  Y=%.1f  Z=%.1f", ext.x, ext.y, ext.z);
    } else if (app.compass.calibrated()) {
        glm::vec3 b = app.compass.bias();
        ImGui::TextColored(ImVec4(0.4f, 0.85f, 0.45f, 1),
                           "Calibrated   bias=(%.1f, %.1f, %.1f)", b.x, b.y, b.z);
        if (ImGui::SmallButton("Reset calibration")) app.compass.reset_calibration();
    } else {
        ImGui::TextDisabled("Uncalibrated — readings may be biased.");
    }
}

}  // namespace

int main(int argc, char** argv) {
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
    glfwSetWindowUserPointer(window, &app);
    glfwSetDropCallback(window, glfwDropCallback);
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

    app.lastFrameTime  = glfwGetTime();
    app.lastRenderTime = app.lastFrameTime;

    // Auto-load the default assembly model so the viewport doesn't start on
    // the placeholder cube. The real load happens through drainPendingModel
    // on the first frame once the GL context is fully primed.
    {
        std::filesystem::path exeDir;
        if (argc > 0 && argv && argv[0]) {
            std::error_code ec;
            exeDir = std::filesystem::absolute(argv[0], ec).parent_path();
            if (ec) exeDir.clear();
        }
        std::string defaultModel = findDefaultModel(exeDir);
        if (!defaultModel.empty()) {
            queueModelLoad(app, defaultModel);
        }
    }

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        drainPendingModel(app);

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
        drawModelPanel(app);
        ImGui::Dummy(ImVec2(0, 6));
        drawOrientationPanel(app);
        ImGui::Dummy(ImVec2(0, 6));
        drawRecordingPanel(app);
        ImGui::Dummy(ImVec2(0, 6));
        drawSensorPanel(app.sensor.latest());
        ImGui::Dummy(ImVec2(0, 6));
        drawGpsPanel(app.sensor.latest());
        ImGui::Dummy(ImVec2(0, 6));
        drawCompassPanel(app);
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

            // Compute precise per-render-frame dt for frame-rate-independent SLERP.
            double renderNow = glfwGetTime();
            float  dt = static_cast<float>(renderNow - app.lastRenderTime);
            app.lastRenderTime = renderNow;
            // Clamp dt — avoid huge jump after a stall (e.g. window resize).
            if (dt > 0.1f) dt = 0.1f;

            auto snap = app.sensor.latest();
            float ox, oy, oz;
            app.sensor.getAngleOffsets(ox, oy, oz);
            app.latestEuler = glm::vec3(snap.angX - ox,
                                        snap.angY - oy,
                                        snap.angZ - oz);

            // Build target quaternion using the correct WitMotion ZYX convention.
            // Head sensor mode allows per-axis inversion for any physical mounting.
            const HeadSensorCfg& hc = app.headCfg;
            app.targetQuat = witMotionQuat(
                app.latestEuler.x, app.latestEuler.y, app.latestEuler.z,
                hc.enabled && hc.invertRoll,
                hc.enabled && hc.invertPitch,
                hc.enabled && hc.invertYaw);

            unsigned int tex = app.renderer.render(app.targetQuat, dt);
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
