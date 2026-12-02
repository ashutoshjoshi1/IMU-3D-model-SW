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
#include <string>
#include <vector>

#include "Compass.h"
#include "IMUSensor.h"
#include "Renderer.h"
#include "SerialPort.h"
#include "Theme.h"

#ifdef IMU3D_HAVE_GEOCODER
#  include "Geocoder.h"
#endif

namespace {

using theme::State;
using theme::px;

constexpr const char* kAppName = "IMU 3D Viewer";

constexpr int kInitialWidth  = 1440;
constexpr int kInitialHeight = 880;
constexpr int kMinWidth      = 1040;
constexpr int kMinHeight     = 640;
constexpr int kDefaultBaud   = 9600;
constexpr int kBaudChoices[] = {9600, 19200, 38400, 57600, 115200, 230400};
constexpr int kBaudCount     = sizeof(kBaudChoices) / sizeof(kBaudChoices[0]);

constexpr const char* kDash = "\xE2\x80\x94";   // em dash: "no reading"
constexpr const char* kDeg  = "\xC2\xB0";       // degree sign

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

float wrap180(float d) {
    d = std::fmod(d + 180.0f, 360.0f);
    if (d < 0.0f) d += 360.0f;
    return d - 180.0f;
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
    std::string lastError;
    std::string recordPath;

    // What the user asked for, so a link that drops on its own reads as
    // "Link lost" instead of quietly turning back into "Disconnected".
    bool        linkExpected = false;
    std::string linkPort;
    int         linkBaud = 0;

    uint64_t lastFrameCount  = 0;
    double   lastFrameTime   = 0.0;
    double   lastRenderTime  = 0.0; // used for SLERP dt
    double   framesPerSec    = 0.0;

    glm::vec3 latestEuler{0.0f};
    glm::quat targetQuat{1.0f, 0.0f, 0.0f, 0.0f};

    HeadSensorCfg headCfg;

    // Theme switch requested this frame. Applied before the next NewFrame():
    // switching mid-frame would be undone by PopStyleColor() restoring the
    // previous theme's values for every colour still pushed.
    bool toggleTheme = false;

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

void startSimulation(AppState& app) {
    std::string err;
    if (app.sensor.openSimulated(err)) {
        app.linkExpected = true;
        app.linkPort     = "Simulation";
        app.linkBaud     = 0;
        app.lastError.clear();
    } else {
        app.linkExpected = false;
        app.lastError    = err;
    }
}

void connectSelected(AppState& app) {
    std::string err;
    const std::string& port = app.ports[app.selectedPort];
    const int baud = kBaudChoices[app.selectedBaud];
    if (app.sensor.open(port, baud, err)) {
        app.linkExpected = true;
        app.linkPort     = port;
        app.linkBaud     = baud;
        app.lastError.clear();
    } else {
        app.linkExpected = false;
        app.lastError    = err;
    }
}

void disconnect(AppState& app) {
    app.sensor.close();
    app.linkExpected = false;
}

// One state for the whole link: the header pill, the connection card chip and
// the band's "Link" field all read from here.
struct LinkView {
    State       state;
    const char* word;
    std::string detail;
};

LinkView linkView(const AppState& app) {
    if (app.sensor.isOpen()) {
        if (app.sensor.isSimulated()) return {State::Waiting, "Simulation", "Synthetic JY901"};
        return {State::Running, "Connected",
                app.linkPort + " \xC2\xB7 " + std::to_string(app.linkBaud)};
    }
    if (app.linkExpected) return {State::Error, "Link lost", app.linkPort};
    return {State::Idle, "Disconnected", ""};
}

// ------------------------------------------------------------ header band

// The viewer's own mark: an attitude-indicator ring with a tilted horizon.
void drawMark(ImDrawList* dl, ImVec2 c, float r) {
    const auto& P = theme::pal();
    const float k = r / 17.0f;
    dl->AddCircle(c, 17.0f * k, theme::u32(P.barAccent), 48, 1.6f * k);
    const float a = -0.26f;  // horizon tilt, radians
    const float ca = std::cos(a), sa = std::sin(a);
    const float L = 11.5f * k;
    dl->AddLine(ImVec2(c.x - ca * L, c.y - sa * L), ImVec2(c.x + ca * L, c.y + sa * L),
                theme::u32(P.barText), 1.6f * k);
    dl->AddCircleFilled(c, 3.6f * k, theme::u32(P.barAccent), 20);
    dl->AddLine(ImVec2(c.x, c.y - 17.0f * k), ImVec2(c.x, c.y - 12.0f * k),
                theme::u32(P.barText), 1.6f * k);
}

void drawBand(AppState& app, const LinkView& link, float height) {
    const auto& P = theme::pal();
    const auto& F = theme::fonts();

    ImGui::PushStyleColor(ImGuiCol_ChildBg, P.barBg);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildBorderSize, 0.0f);
    ImGui::BeginChild("band", ImVec2(0, height), ImGuiChildFlags_None,
                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar(3);
    ImGui::PopStyleColor();

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 o  = ImGui::GetWindowPos();
    const ImVec2 sz = ImGui::GetWindowSize();
    const float rule = px(3);
    dl->AddRectFilled(ImVec2(o.x, o.y + sz.y - rule), ImVec2(o.x + sz.x, o.y + sz.y),
                      theme::u32(P.barAccent));
    const float midY = o.y + (sz.y - rule) * 0.5f;

    // Right cluster first, so the metadata knows how much room it has.
    float right = o.x + sz.x - px(20);
    const float chipW = theme::chipWidth(link.word);
    ImGui::SetCursorScreenPos(ImVec2(right - chipW, midY - theme::chipHeight() * 0.5f));
    theme::chip(link.state, link.word, true);
    right -= chipW + px(12);

    const bool dark = theme::mode() == theme::Mode::Dark;
    const char* toggle = dark ? "Light theme" : "Dark theme";
    ImGui::PushFont(F.small);
    const ImVec2 ts = ImGui::CalcTextSize(toggle);
    const float tw = ts.x + px(20);
    const float th = ts.y + px(10);
    ImGui::SetCursorScreenPos(ImVec2(right - tw, midY - th * 0.5f));
    ImGui::PushStyleColor(ImGuiCol_Button,        ImVec4(1, 1, 1, 0.00f));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(1, 1, 1, 0.08f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive,  ImVec4(1, 1, 1, 0.14f));
    ImGui::PushStyleColor(ImGuiCol_Text,          P.barText2);
    ImGui::PushStyleColor(ImGuiCol_Border,        ImVec4(P.barText3.x, P.barText3.y, P.barText3.z, 0.5f));
    if (ImGui::Button(toggle, ImVec2(tw, th))) app.toggleTheme = true;
    ImGui::PopStyleColor(5);
    ImGui::PopFont();
    const float limit = right - tw - px(24);

    // Mark + wordmark.
    float x = o.x + px(20);
    drawMark(dl, ImVec2(x + px(15), midY), px(15));
    x += px(30) + px(12);
    ImFont* wm = F.wordmark;
    dl->AddText(wm, wm->FontSize, ImVec2(x, midY - wm->FontSize * 0.55f),
                theme::u32(P.barText), kAppName);
    x += wm->CalcTextSizeA(wm->FontSize, FLT_MAX, 0.0f, kAppName).x + px(20);

    // Metadata blocks, dropped from the right when the window is narrow.
    auto meta = [&](const char* key, const std::string& value) {
        ImFont* kf = F.monoSmall;
        ImFont* vf = F.mono;
        const float w = std::max(theme::labelWidth(key, kf),
                                 vf->CalcTextSizeA(vf->FontSize, FLT_MAX, 0.0f, value.c_str()).x);
        if (x + px(20) + w > limit) { x = limit; return; }
        dl->AddLine(ImVec2(x, midY - px(16)), ImVec2(x, midY + px(16)),
                    theme::u32(ImVec4(1, 1, 1, 0.22f)), 1.0f);
        x += px(20);
        const float top = midY - (kf->FontSize + px(3) + vf->FontSize) * 0.5f;
        theme::labelAt(dl, ImVec2(x, top), key, P.barText3, kf, 0.08f);
        dl->AddText(vf, vf->FontSize, ImVec2(x, top + kf->FontSize + px(3)),
                    theme::u32(P.barText), value.c_str());
        x += w + px(20);
    };

    char buf[64];
    meta("Sensor", "WitMotion JY901");
    meta("Link", link.detail.empty() ? std::string(kDash) : link.detail);
    if (app.sensor.isOpen()) std::snprintf(buf, sizeof(buf), "%.0f fr/s", app.framesPerSec);
    else                     std::snprintf(buf, sizeof(buf), "%s", kDash);
    meta("Stream", buf);
    if (app.compass.has_reading())
        std::snprintf(buf, sizeof(buf), "%.1f%s %s", app.compass.heading(), kDeg, app.compass.cardinal());
    else
        std::snprintf(buf, sizeof(buf), "%s", kDash);
    meta("Heading", buf);

    ImGui::SetCursorScreenPos(o);
    ImGui::Dummy(sz);
    ImGui::EndChild();
}

// ------------------------------------------------------------ left column

void drawConnectionCard(AppState& app, const LinkView& link) {
    theme::beginCard("conn", "01", "Connection", &link.state, link.word);
    const auto& P = theme::pal();
    const bool open = app.sensor.isOpen();

    if (open) ImGui::BeginDisabled();
    theme::fieldLabel("Port");
    const float scanW = ImGui::CalcTextSize("Scan").x + ImGui::GetStyle().FramePadding.x * 2.0f;
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - scanW - ImGui::GetStyle().ItemSpacing.x);
    const char* preview = (app.selectedPort >= 0 &&
                           app.selectedPort < static_cast<int>(app.ports.size()))
                              ? app.ports[app.selectedPort].c_str()
                              : "No ports found";
    ImGui::PushFont(theme::fonts().mono);
    if (ImGui::BeginCombo("##port", preview)) {
        for (int i = 0; i < static_cast<int>(app.ports.size()); ++i) {
            const bool selected = (app.selectedPort == i);
            if (ImGui::Selectable(app.ports[i].c_str(), selected)) app.selectedPort = i;
            if (selected) ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }
    ImGui::PopFont();
    ImGui::SameLine();
    if (ImGui::Button("Scan", ImVec2(scanW, 0))) refreshPorts(app);

    theme::fieldLabel("Baud rate");
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::PushFont(theme::fonts().mono);
    if (ImGui::BeginCombo("##baud", std::to_string(kBaudChoices[app.selectedBaud]).c_str())) {
        for (int i = 0; i < kBaudCount; ++i) {
            const bool selected = (app.selectedBaud == i);
            if (ImGui::Selectable(std::to_string(kBaudChoices[i]).c_str(), selected)) {
                app.selectedBaud = i;
            }
        }
        ImGui::EndCombo();
    }
    ImGui::PopFont();
    if (open) ImGui::EndDisabled();

    if (!open) {
        const bool canConnect = app.selectedPort >= 0;
        if (!canConnect) ImGui::BeginDisabled();
        if (theme::primaryButton("Connect")) connectSelected(app);
        if (!canConnect) ImGui::EndDisabled();
        if (ImGui::Button("Simulate (no hardware)", ImVec2(-FLT_MIN, 0))) startSimulation(app);
    } else {
        const char* label = app.sensor.isSimulated() ? "Stop simulation" : "Disconnect";
        if (ImGui::Button(label, ImVec2(-FLT_MIN, 0))) disconnect(app);
    }

    if (!app.lastError.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, P.error);
        ImGui::TextWrapped("%s", app.lastError.c_str());
        ImGui::PopStyleColor();
    } else if (link.state == State::Error) {
        ImGui::PushStyleColor(ImGuiCol_Text, P.error);
        ImGui::TextWrapped("No data from %s. Check the cable and connect again.",
                           app.linkPort.c_str());
        ImGui::PopStyleColor();
    } else if (!open && app.ports.empty()) {
        ImGui::PushFont(theme::fonts().small);
        ImGui::PushStyleColor(ImGuiCol_Text, P.text3);
        ImGui::TextWrapped("No serial ports found. Plug in the sensor and press Scan, "
                           "or run the simulator.");
        ImGui::PopStyleColor();
        ImGui::PopFont();
    }

    theme::pair("Bytes",  "%llu", static_cast<unsigned long long>(app.sensor.rawByteCount()));
    theme::pair("Frames", "%llu", static_cast<unsigned long long>(app.sensor.frameCount()));
    theme::pair("Rate",   "%.1f frames/s", app.framesPerSec);
    theme::endCard();
}

void drawOrientationCard(AppState& app) {
    theme::beginCard("orient", "02", "Orientation");
    const auto& P = theme::pal();

    if (ImGui::Button("Zero orientation", ImVec2(-FLT_MIN, 0))) {
        app.sensor.zeroAngles();
        app.renderer.reset_orientation();
    }
    float ox, oy, oz;
    app.sensor.getAngleOffsets(ox, oy, oz);
    theme::pair("Offset", "%.1f  %.1f  %.1f", ox, oy, oz);

    theme::fieldLabel("Smoothing");
    float tau = app.renderer.smooth_tau();
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##tau", &tau, 0.005f, 0.150f, "Tau %.3f s")) {
        app.renderer.set_smooth_tau(tau);
    }
    ImGui::PushFont(theme::fonts().small);
    ImGui::PushStyleColor(ImGuiCol_Text, P.text3);
    ImGui::TextWrapped("Lower is faster. About 0.02 s for head tracking, 0.05 s for a device.");
    ImGui::PopStyleColor();
    ImGui::PopFont();

    HeadSensorCfg& h = app.headCfg;
    bool changed = false;
    changed |= ImGui::Checkbox("Head sensor mode (Pandora)", &h.enabled);
    if (h.enabled) {
        changed |= ImGui::Checkbox("Invert roll (tilt)", &h.invertRoll);
        changed |= ImGui::Checkbox("Invert pitch (nod)", &h.invertPitch);
        changed |= ImGui::Checkbox("Invert yaw (turn)",  &h.invertYaw);
        ImGui::PushFont(theme::fonts().small);
        ImGui::PushStyleColor(ImGuiCol_Text, P.text3);
        ImGui::TextWrapped("Flip an axis if the model moves opposite to the head.");
        ImGui::PopStyleColor();
        ImGui::PopFont();
        if (changed) {
            // Apply tighter smoothing when head mode is activated.
            app.renderer.set_smooth_tau(0.020f);
        }
    }
    theme::endCard();
}

void drawModelCard(AppState& app) {
    theme::beginCard("model", "03", "3D model");
    const auto& P = theme::pal();

    theme::pair("Loaded", "%s", app.renderer.has_model() ? app.renderer.model_name().c_str()
                                                          : "Default cube");
    ImGui::SetNextItemWidth(-FLT_MIN);
    const bool submitted = ImGui::InputTextWithHint(
        "##modelpath", "Path to .glb or .gltf",
        app.modelPathInput, IM_ARRAYSIZE(app.modelPathInput),
        ImGuiInputTextFlags_EnterReturnsTrue);

    const float half = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f;
    if (ImGui::Button("Load", ImVec2(half, 0)) || submitted) {
        if (app.modelPathInput[0] != '\0') queueModelLoad(app, app.modelPathInput);
    }
    ImGui::SameLine();
    const bool hasModel = app.renderer.has_model();
    if (!hasModel) ImGui::BeginDisabled();
    if (ImGui::Button("Reset to cube", ImVec2(half, 0))) {
        app.renderer.clear_model();
        app.modelError.clear();
    }
    if (!hasModel) ImGui::EndDisabled();

    if (!app.modelError.empty()) {
        ImGui::PushStyleColor(ImGuiCol_Text, P.error);
        ImGui::TextWrapped("%s", app.modelError.c_str());
        ImGui::PopStyleColor();
    } else {
        ImGui::PushFont(theme::fonts().small);
        ImGui::PushStyleColor(ImGuiCol_Text, P.text3);
        ImGui::TextWrapped("Or drag a .glb or .gltf file onto the window.");
        ImGui::PopStyleColor();
        ImGui::PopFont();
    }
    theme::endCard();
}

void drawRecordingCard(AppState& app) {
    const bool rec = app.sensor.recording();
    const State st = rec ? State::Waiting : State::Idle;
    theme::beginCard("rec", "04", "Recording", &st, rec ? "Recording" : "Off");
    const auto& P = theme::pal();

    if (!rec) {
        if (theme::primaryButton("Start recording")) {
            std::string path = defaultCsvPath();
            std::string err;
            if (app.sensor.startRecording(path, err)) {
                app.recordPath = path;
            } else {
                app.lastError = err;
            }
        }
    } else if (ImGui::Button("Stop recording", ImVec2(-FLT_MIN, 0))) {
        app.sensor.stopRecording();
    }

    if (rec) {
        theme::pair("File", "%s", app.recordPath.c_str());
        theme::pair("Samples", "%llu", static_cast<unsigned long long>(app.sensor.sampleCount()));
    } else if (!app.recordPath.empty()) {
        theme::pair("Last file", "%s", app.recordPath.c_str());
    } else {
        ImGui::PushFont(theme::fonts().small);
        ImGui::PushStyleColor(ImGuiCol_Text, P.text3);
        ImGui::TextWrapped("Writes a timestamped CSV to the working folder.");
        ImGui::PopStyleColor();
        ImGui::PopFont();
    }
    theme::endCard();
}

#ifdef IMU3D_HAVE_GEOCODER
void drawLocationCard(AppState& app, const IMUSensor::Snapshot& snap) {
    const bool busy = app.geocoder.inFlight();
    const State st = busy ? State::Waiting : State::Idle;
    theme::beginCard("loc", "05", "Location", &st, busy ? "Looking up" : "Idle");
    const auto& P = theme::pal();

    const bool coordsLook  = snap.hasLocation &&
                             (snap.latitude != 0.0 || snap.longitude != 0.0) &&
                             snap.latitude  >= -90.0  && snap.latitude  <= 90.0 &&
                             snap.longitude >= -180.0 && snap.longitude <= 180.0;
    const bool fixLooksGood = !snap.hasFix || snap.satellites >= 3;
    const bool canLookup = coordsLook && fixLooksGood && !busy;

    if (snap.hasLocation && !coordsLook) {
        ImGui::PushStyleColor(ImGuiCol_Text, P.waiting);
        ImGui::TextWrapped("Coordinates out of range. Waiting for a valid fix.");
        ImGui::PopStyleColor();
    } else if (snap.hasFix && !fixLooksGood) {
        ImGui::PushStyleColor(ImGuiCol_Text, P.waiting);
        ImGui::TextWrapped("Only %d satellite(s). A fix needs at least 3.", snap.satellites);
        ImGui::PopStyleColor();
    }

    if (!canLookup) ImGui::BeginDisabled();
    if (ImGui::Button("Look up address", ImVec2(-FLT_MIN, 0))) {
        app.geocoder.requestLookup(snap.latitude, snap.longitude);
        app.geoStatus = "Looking up...";
    }
    if (!canLookup) ImGui::EndDisabled();

    if (busy) {
        ImGui::TextDisabled("Querying OpenStreetMap...");
    } else {
        const auto r = app.geocoder.lastResult();
        if (!r.ok && r.error.empty() && r.display.empty()) {
            ImGui::TextDisabled("%s", app.geoStatus.c_str());
        } else if (!r.ok) {
            ImGui::PushStyleColor(ImGuiCol_Text, P.error);
            ImGui::TextWrapped("Error: %s", r.error.c_str());
            ImGui::PopStyleColor();
        } else {
            if (!r.road.empty())    theme::pair("Street",  "%s", r.road.c_str());
            if (!r.city.empty())    theme::pair("City",    "%s", r.city.c_str());
            if (!r.state.empty())   theme::pair("State",   "%s", r.state.c_str());
            if (!r.country.empty()) theme::pair("Country", "%s", r.country.c_str());
            if (!r.display.empty()) {
                ImGui::PushStyleColor(ImGuiCol_Text, P.text2);
                ImGui::TextWrapped("%s", r.display.c_str());
                ImGui::PopStyleColor();
            }
        }
    }
    theme::endCard();
}
#endif

// ----------------------------------------------------------- right column

void drawAttitudeCard(AppState& app, const IMUSensor::Snapshot& s) {
    theme::beginCard("att", "05", "Attitude", nullptr, nullptr, 0.0f,
                     app.headCfg.enabled ? "HEAD MODE" : nullptr);
    char roll[24], pitch[24], yaw[24];
    if (s.hasAngle) {
        std::snprintf(roll,  sizeof(roll),  "%.1f%s", wrap180(app.latestEuler.x), kDeg);
        std::snprintf(pitch, sizeof(pitch), "%.1f%s", wrap180(app.latestEuler.y), kDeg);
        std::snprintf(yaw,   sizeof(yaw),   "%.1f%s", wrap180(app.latestEuler.z), kDeg);
    } else {
        std::snprintf(roll,  sizeof(roll),  "%s", kDash);
        std::snprintf(pitch, sizeof(pitch), "%s", kDash);
        std::snprintf(yaw,   sizeof(yaw),   "%s", kDash);
    }
    const float gap = px(8);
    const float w = (ImGui::GetContentRegionAvail().x - 2.0f * gap) / 3.0f;
    theme::tile("Roll",  roll,  "X axis", w); ImGui::SameLine(0, gap);
    theme::tile("Pitch", pitch, "Y axis", w); ImGui::SameLine(0, gap);
    theme::tile("Yaw",   yaw,   "Z axis", w);
    theme::endCard();
}

void drawCompassRose(float heading, float diameter, bool ready) {
    const auto& P = theme::pal();
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const float  pad    = px(8);
    const float  radius = (diameter - 2.0f * pad) * 0.5f;
    const ImVec2 center(origin.x + diameter * 0.5f, origin.y + diameter * 0.5f);
    constexpr float kPi = 3.14159265358979f;

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImU32 dial      = theme::u32(P.surface2);
    const ImU32 ring      = theme::u32(P.border2);
    const ImU32 tickMajor = theme::u32(P.text2);
    const ImU32 tickMinor = theme::u32(P.text4);
    const ImU32 textCol   = theme::u32(P.text2);
    const ImU32 north     = theme::u32(P.accent);
    const ImU32 needleN   = theme::u32(P.accent, ready ? 1.0f : 0.35f);
    const ImU32 needleS   = theme::u32(P.border2, ready ? 1.0f : 0.5f);
    const ImU32 pointer   = theme::u32(P.text);

    dl->AddCircleFilled(center, radius + px(2), dial, 64);
    dl->AddCircle(center, radius, ring, 64, 1.5f);

    ImFont* lf = theme::fonts().monoSmall;
    for (int i = 0; i < 24; ++i) {
        const float angleDeg = static_cast<float>(i) * 15.0f;
        const float a = (angleDeg - heading) * kPi / 180.0f - kPi * 0.5f;  // 0° at top
        const float ca = std::cos(a), sa = std::sin(a);
        const bool major = (i % 6) == 0;  // N/E/S/W
        const float inner = radius * (major ? 0.82f : 0.90f);
        const float outer = radius * 0.98f;
        dl->AddLine(ImVec2(center.x + ca * inner, center.y + sa * inner),
                    ImVec2(center.x + ca * outer, center.y + sa * outer),
                    major ? tickMajor : tickMinor, major ? 2.0f : 1.0f);
        if (major) {
            static const char* kLabels[4] = {"N", "E", "S", "W"};
            const char* lbl = kLabels[(i / 6) & 3];
            const float labR = radius * 0.66f;
            const ImVec2 ts = lf->CalcTextSizeA(lf->FontSize, FLT_MAX, 0.0f, lbl);
            dl->AddText(lf, lf->FontSize,
                        ImVec2(center.x + ca * labR - ts.x * 0.5f, center.y + sa * labR - ts.y * 0.5f),
                        i == 0 ? north : textCol, lbl);
        }
    }

    // Needle points at world north, which sits at -heading on screen.
    const float a = -heading * kPi / 180.0f - kPi * 0.5f;
    const float ca = std::cos(a), sa = std::sin(a);
    const ImVec2 tipN (center.x + ca * radius * 0.58f, center.y + sa * radius * 0.58f);
    const ImVec2 tipS (center.x - ca * radius * 0.58f, center.y - sa * radius * 0.58f);
    const ImVec2 sideL(center.x - sa * radius * 0.09f, center.y + ca * radius * 0.09f);
    const ImVec2 sideR(center.x + sa * radius * 0.09f, center.y - ca * radius * 0.09f);
    dl->AddTriangleFilled(tipN, sideL, sideR, needleN);
    dl->AddTriangleFilled(tipS, sideL, sideR, needleS);
    dl->AddCircleFilled(center, radius * 0.06f, theme::u32(P.surface), 20);

    // Fixed lubber mark: the way the device faces.
    const ImVec2 pTop(center.x, center.y - radius - px(4));
    const ImVec2 pL  (center.x - px(6), center.y - radius + px(8));
    const ImVec2 pR  (center.x + px(6), center.y - radius + px(8));
    dl->AddTriangleFilled(pTop, pL, pR, pointer);

    ImGui::Dummy(ImVec2(diameter, diameter));
}

void drawCompassCard(AppState& app) {
    State st = State::Idle;
    const char* word = "Uncalibrated";
    if (app.compass.calibrating())      { st = State::Waiting; word = "Calibrating"; }
    else if (app.compass.calibrated())  { st = State::Running; word = "Calibrated"; }
    theme::beginCard("compass", "06", "Compass", &st, word);
    const auto& P = theme::pal();
    const auto& F = theme::fonts();

    const bool  ready   = app.compass.has_reading();
    const float heading = ready ? app.compass.heading() : 0.0f;

    if (ready) {
        ImGui::PushFont(F.monoValue);
        ImGui::Text("%.1f%s", heading, kDeg);
        ImGui::PopFont();
        ImGui::SameLine(0, px(10));
        ImGui::SetCursorPosY(ImGui::GetCursorPosY() + (F.monoValue->FontSize - F.body->FontSize) * 0.7f);
        ImGui::PushStyleColor(ImGuiCol_Text, P.text3);
        ImGui::TextUnformatted(app.compass.cardinal());
        ImGui::PopStyleColor();
    } else {
        ImGui::TextDisabled("Waiting for magnetometer and angle data");
    }

    const float avail = ImGui::GetContentRegionAvail().x;
    const float d = std::min(avail, px(196));
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + (avail - d) * 0.5f);
    drawCompassRose(heading, d, ready);

    theme::fieldLabel("Source");
    int srcIdx = app.compass.source() == Compass::Source::Magnetometer ? 0 : 1;
    const char* kSources[2] = {"Magnetometer (tilt-compensated)", "IMU yaw (fused)"};
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo("##compassSource", kSources[srcIdx])) {
        for (int i = 0; i < 2; ++i) {
            if (ImGui::Selectable(kSources[i], srcIdx == i)) {
                app.compass.set_source(i == 0 ? Compass::Source::Magnetometer
                                              : Compass::Source::ImuYaw);
            }
        }
        ImGui::EndCombo();
    }

    const float half = (avail - ImGui::GetStyle().ItemSpacing.x) * 0.5f;
    ImGui::BeginGroup();
    theme::fieldLabel("Declination");
    float decl = app.compass.declination();
    ImGui::SetNextItemWidth(half);
    if (ImGui::DragFloat("##declination", &decl, 0.05f, -30.0f, 30.0f, "%.2f\xC2\xB0")) {
        app.compass.set_declination(decl);
    }
    ImGui::EndGroup();
    ImGui::SameLine();
    ImGui::BeginGroup();
    theme::fieldLabel("Smoothing");
    float sm = app.compass.smoothing();
    ImGui::SetNextItemWidth(half);
    if (ImGui::SliderFloat("##smoothing", &sm, 0.02f, 1.0f, "%.2f")) {
        app.compass.set_smoothing(sm);
    }
    ImGui::EndGroup();

    if (!app.compass.calibrating()) {
        if (ImGui::Button("Start calibration", ImVec2(-FLT_MIN, 0))) app.compass.start_calibration();
    } else {
        if (theme::primaryButton("Finish calibration")) app.compass.stop_calibration();
    }

    if (app.compass.calibrating()) {
        const glm::vec3 ext = app.compass.extent();
        ImGui::PushStyleColor(ImGuiCol_Text, P.text2);
        ImGui::TextWrapped("Rotate the sensor through all three axes in a figure-8. "
                           "%d samples so far.", app.compass.calibration_samples());
        ImGui::PopStyleColor();
        theme::pair("Spread", "%.0f  %.0f  %.0f", ext.x, ext.y, ext.z);
    } else if (app.compass.calibrated()) {
        const glm::vec3 b = app.compass.bias();
        theme::pair("Bias", "%.1f  %.1f  %.1f", b.x, b.y, b.z);
        if (ImGui::SmallButton("Reset calibration")) app.compass.reset_calibration();
    } else {
        ImGui::PushFont(F.small);
        ImGui::PushStyleColor(ImGuiCol_Text, P.text3);
        ImGui::TextWrapped("Readings may be biased until the magnetometer is calibrated.");
        ImGui::PopStyleColor();
        ImGui::PopFont();
    }
    theme::endCard();
}

void drawSensorsCard(const IMUSensor::Snapshot& s) {
    theme::beginCard("sensors", "07", "Sensors");
    const auto& P = theme::pal();
    const auto& F = theme::fonts();

    auto rightAligned = [&](const char* text, const ImVec4& col) {
        ImGui::PushFont(F.mono);
        const float w = ImGui::CalcTextSize(text).x;
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x - w);
        ImGui::TextColored(col, "%s", text);
        ImGui::PopFont();
    };

    if (ImGui::BeginTable("##sensors", 4,
                          ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp)) {
        ImGui::TableSetupColumn("##name", ImGuiTableColumnFlags_WidthStretch, 1.25f);
        ImGui::TableSetupColumn("##x",    ImGuiTableColumnFlags_WidthStretch, 1.0f);
        ImGui::TableSetupColumn("##y",    ImGuiTableColumnFlags_WidthStretch, 1.0f);
        ImGui::TableSetupColumn("##z",    ImGuiTableColumnFlags_WidthStretch, 1.0f);

        ImGui::TableNextRow(ImGuiTableRowFlags_Headers);
        const char* heads[4] = {"Sensor", "X", "Y", "Z"};
        for (int i = 0; i < 4; ++i) {
            ImGui::TableSetColumnIndex(i);
            if (i > 0) {
                ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x -
                                     theme::labelWidth(heads[i]));
            }
            theme::label(heads[i], P.text3);
        }

        auto row = [&](const char* name, const char* unit, bool has,
                       float x, float y, float z, const char* fmt) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::TextUnformatted(name);
            ImGui::SameLine(0, px(6));
            ImGui::SetCursorPosY(ImGui::GetCursorPosY() +
                                 (F.body->FontSize - F.monoSmall->FontSize) * 0.6f);
            ImGui::PushFont(F.monoSmall);   // units keep their case: g, not G
            ImGui::TextColored(P.text3, "%s", unit);
            ImGui::PopFont();
            const float v[3] = {x, y, z};
            for (int i = 0; i < 3; ++i) {
                ImGui::TableSetColumnIndex(i + 1);
                char buf[32];
                if (has) std::snprintf(buf, sizeof(buf), fmt, v[i]);
                else     std::snprintf(buf, sizeof(buf), "%s", kDash);
                rightAligned(buf, has ? P.text : P.text4);
            }
        };
        row("Accel", "g",   s.hasAcc,  s.accX,  s.accY,  s.accZ,  "%.3f");
        row("Gyro",  "dps", s.hasGyro, s.gyroX, s.gyroY, s.gyroZ, "%.2f");
        row("Mag",   "raw", s.hasMag,  s.magX,  s.magY,  s.magZ,  "%.0f");
        ImGui::EndTable();
    }
    if (s.hasAcc || s.hasGyro) theme::pair("Temp", "%.2f %sC", s.temp, kDeg);
    else                       theme::pair("Temp", "%s", kDash);
    theme::endCard();
}

void drawGpsCard(const IMUSensor::Snapshot& s) {
    State st = State::Idle;
    const char* word = "No fix";
    if (s.hasLocation) {
        const bool weak = s.hasFix && s.satellites < 3;
        st   = weak ? State::Waiting : State::Running;
        word = weak ? "Weak fix" : "Fix";
    }
    theme::beginCard("gps", "08", "GPS", &st, word);

    if (s.hasLocation) {
        theme::pair("Latitude",  "% .7f%s", s.latitude,  kDeg);
        theme::pair("Longitude", "% .7f%s", s.longitude, kDeg);
    } else {
        ImGui::TextDisabled("No position yet");
    }
    if (s.hasMotion) {
        theme::pair("Altitude", "%.1f m", s.altitude);
        theme::pair("Course",   "%.1f%s", s.course, kDeg);
        theme::pair("Speed",    "%.2f km/h", s.groundSpeed);
    }
    if (s.hasFix) {
        theme::pair("Satellites", "%d", s.satellites);
        theme::pair("DOP", "H %.2f  V %.2f  P %.2f", s.hdop, s.vdop, s.pdop);
    }
    theme::endCard();
}

// ---------------------------------------------------------------- center

void drawViewportCard(AppState& app, float height) {
    const auto& P = theme::pal();
    const std::string note = app.renderer.has_model() ? app.renderer.model_name()
                                                      : std::string("Default cube");
    theme::beginCard("view", nullptr, "3D view", nullptr, nullptr, height, note.c_str());

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const int vw = static_cast<int>(avail.x);
    const int vh = static_cast<int>(avail.y);
    if (vw > 1 && vh > 1) {
        app.renderer.resize(vw, vh);

        // Precise per-render-frame dt for frame-rate-independent SLERP.
        const double renderNow = glfwGetTime();
        float dt = static_cast<float>(renderNow - app.lastRenderTime);
        app.lastRenderTime = renderNow;
        if (dt > 0.1f) dt = 0.1f;  // avoid a jump after a stall (e.g. resize)

        app.renderer.set_clear_color(glm::vec3(P.viewport.x, P.viewport.y, P.viewport.z));
        const unsigned int tex = app.renderer.render(app.targetQuat, dt);
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        // Flip V so the framebuffer renders right-side up inside ImGui.
        ImGui::Image((ImTextureID)(intptr_t)tex,
                     ImVec2(static_cast<float>(vw), static_cast<float>(vh)),
                     ImVec2(0, 1), ImVec2(1, 0));

        // Inset border and axis legend.
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 p1(p0.x + static_cast<float>(vw), p0.y + static_cast<float>(vh));
        dl->AddRect(p0, p1, theme::u32(P.border), px(5));

        ImFont* f = theme::fonts().monoSmall;
        const float pad = px(10);
        float x = p0.x + pad;
        const float y = p1.y - pad - f->FontSize;
        const struct { const char* name; ImU32 col; } axes[3] = {
            {"X", IM_COL32(230, 71, 71, 255)},
            {"Y", IM_COL32(77, 204, 97, 255)},
            {"Z", IM_COL32(77, 140, 255, 255)},
        };
        for (const auto& a : axes) {
            dl->AddRectFilled(ImVec2(x, y + f->FontSize * 0.5f - px(1.5f)),
                              ImVec2(x + px(12), y + f->FontSize * 0.5f + px(1.5f)), a.col);
            x += px(16);
            dl->AddText(f, f->FontSize, ImVec2(x, y), theme::u32(P.text3), a.name);
            x += px(18);
        }
    }
    theme::endCard();
}

// A transparent, scrollable column that holds a stack of cards.
void beginColumn(const char* id, float w, float h) {
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::BeginChild(id, ImVec2(w, h), ImGuiChildFlags_None, ImGuiWindowFlags_NoBackground);
    ImGui::PopStyleVar();
}

}  // namespace

int main(int argc, char** argv) {
    bool startSimulated = false;
    bool startLight     = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--simulate") == 0 || std::strcmp(argv[i], "--sim") == 0) {
            startSimulated = true;
        } else if (std::strcmp(argv[i], "--light") == 0) {
            startLight = true;
        } else if (std::strcmp(argv[i], "--dark") == 0) {
            startLight = false;
        }
    }

    glfwSetErrorCallback(glfwErrorCallback);
    if (!glfwInit()) {
        std::fprintf(stderr, "Failed to initialize GLFW\n");
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
    glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE);

    GLFWwindow* window = glfwCreateWindow(kInitialWidth, kInitialHeight,
                                          kAppName, nullptr, nullptr);
    if (!window) {
        std::fprintf(stderr, "Failed to create window\n");
        glfwTerminate();
        return 1;
    }

    // Keep the scaled window inside the monitor's work area, centred.
    float xscale = 1.0f, yscale = 1.0f;
    glfwGetWindowContentScale(window, &xscale, &yscale);
    if (GLFWmonitor* mon = glfwGetPrimaryMonitor()) {
        int wx = 0, wy = 0, ww = 0, wh = 0;
        glfwGetMonitorWorkarea(mon, &wx, &wy, &ww, &wh);
        int w = 0, h = 0;
        glfwGetWindowSize(window, &w, &h);
        if (ww > 0 && wh > 0) {
            w = std::min(w, static_cast<int>(ww * 0.94f));
            h = std::min(h, static_cast<int>(wh * 0.92f));
            glfwSetWindowSize(window, w, h);
            glfwSetWindowPos(window, wx + (ww - w) / 2, wy + (wh - h) / 2);
        }
    }
    glfwSetWindowSizeLimits(window,
                            static_cast<int>(kMinWidth * xscale),
                            static_cast<int>(kMinHeight * yscale),
                            GLFW_DONT_CARE, GLFW_DONT_CARE);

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
    io.IniFilename = nullptr;   // layout is fixed in code; nothing to persist

    std::string themeErr;
    if (!theme::init(startLight ? theme::Mode::Light : theme::Mode::Dark, xscale, themeErr)) {
        std::fprintf(stderr, "Theme fonts unavailable (%s); using the default font\n",
                     themeErr.c_str());
    }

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

    if (startSimulated) startSimulation(app);

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        drainPendingModel(app);

        // Rolling frame-rate metric for the link stats.
        const double now = glfwGetTime();
        const uint64_t fc = app.sensor.frameCount();
        const double dt = now - app.lastFrameTime;
        if (dt >= 0.5) {
            app.framesPerSec = static_cast<double>(fc - app.lastFrameCount) / dt;
            app.lastFrameCount = fc;
            app.lastFrameTime  = now;
        }

        // One snapshot per frame feeds every card, the compass and the model.
        const IMUSensor::Snapshot snap = app.sensor.latest();
        app.compass.update(snap);
        float ox, oy, oz;
        app.sensor.getAngleOffsets(ox, oy, oz);
        app.latestEuler = glm::vec3(snap.angX - ox, snap.angY - oy, snap.angZ - oz);
        // Build target quaternion using the WitMotion ZYX convention. Head
        // sensor mode allows per-axis inversion for any physical mounting.
        const HeadSensorCfg& hc = app.headCfg;
        app.targetQuat = witMotionQuat(app.latestEuler.x, app.latestEuler.y, app.latestEuler.z,
                                       hc.enabled && hc.invertRoll,
                                       hc.enabled && hc.invertPitch,
                                       hc.enabled && hc.invertYaw);
        const LinkView link = linkView(app);

        if (app.toggleTheme) {
            app.toggleTheme = false;
            theme::setMode(theme::mode() == theme::Mode::Dark ? theme::Mode::Light
                                                              : theme::Mode::Dark);
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(vp->WorkPos);
        ImGui::SetNextWindowSize(vp->WorkSize);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
        ImGui::Begin("root", nullptr,
                     ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus);
        ImGui::PopStyleVar();

        const float bandH = px(62);
        ImGui::SetCursorPos(ImVec2(0, 0));
        drawBand(app, link, bandH);

        const float pad     = px(12);
        const float bodyH   = vp->WorkSize.y - bandH - 2.0f * pad;
        const float leftW   = px(310);
        const float rightW  = px(372);
        const float centerW = std::max(px(240), vp->WorkSize.x - leftW - rightW - 4.0f * pad);

        ImGui::SetCursorPos(ImVec2(pad, bandH + pad));
        beginColumn("left", leftW, bodyH);
        drawConnectionCard(app, link);
        drawOrientationCard(app);
        drawModelCard(app);
        drawRecordingCard(app);
#ifdef IMU3D_HAVE_GEOCODER
        drawLocationCard(app, snap);
#endif
        ImGui::EndChild();

        ImGui::SameLine(0, pad);
        beginColumn("center", centerW, bodyH);
        drawViewportCard(app, bodyH);
        ImGui::EndChild();

        ImGui::SameLine(0, pad);
        beginColumn("right", rightW, bodyH);
        drawAttitudeCard(app, snap);
        drawCompassCard(app);
        drawSensorsCard(snap);
        drawGpsCard(snap);
        ImGui::EndChild();

        ImGui::End();

        ImGui::Render();
        int fbw, fbh;
        glfwGetFramebufferSize(window, &fbw, &fbh);
        glViewport(0, 0, fbw, fbh);
        const ImVec4 bg = theme::pal().canvas;
        glClearColor(bg.x, bg.y, bg.z, 1.0f);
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
