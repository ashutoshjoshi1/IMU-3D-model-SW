# x-IMU 3D Viewer — Full Build Specification

> This document instructs Claude Code to build a C++ desktop application for the
> **x-io Technologies x-IMU** (original, firmware ≥ v2.x) that is functionally
> identical to the existing WitMotion `imu3d` project in this repository, but
> adapted for the x-IMU serial protocol. Read the existing source carefully
> before coding — reuse every file that does not need changing.

---

## 1. What Already Exists (Do Not Duplicate)

The following files in `src/` are **protocol-independent** and must be reused
exactly as written. Only update them if a new feature requires it.

| File | Purpose |
|------|---------|
| `Renderer.h / .cpp` | OpenGL offscreen FBO, SLERP smoothing, GLB/glTF loader |
| `ModelLoader.h / .cpp` | tinygltf mesh loader |
| `Compass.h / .cpp` | Heading engine (mag tilt-comp + IMU yaw) |
| `SerialPort.h / .cpp` | Cross-platform UART read/write |

`CMakeLists.txt` needs additions described in §9.
`main.cpp` needs targeted edits described in §8.

---

## 2. Target Hardware: x-IMU

- **Manufacturer:** x-io Technologies (https://x-io.co.uk/x-imu/)
- **Communication:** USB CDC (virtual COM port), also supports Bluetooth SPP
- **Default baud:** 115200 (8N1)
- **Orientation output:** native quaternion (no Euler-to-quat conversion needed)
- **Sensors:** ADXL345 accelerometer, ITG-3200 gyroscope, HMC5883L magnetometer,
  internal thermometer, battery voltage monitor
- **No GPS** (remove GPS and Location panels from the UI)
- **New UI element:** battery voltage panel

---

## 3. x-IMU Serial Protocol

### 3.1 Frame Structure

Every packet has the form:

```
[ PacketType : u8 ] [ Data : N bytes ] [ Checksum : u8 ]
```

- `Checksum = XOR of all bytes from PacketType through the last data byte`
- There is **no start-of-frame byte** (unlike WitMotion's 0x55). Sync is
  achieved by scanning for a valid (type, length, checksum) triplet.
- Packet lengths are fixed per type (see table below). The parser must know
  the length for each type to find the checksum byte.

### 3.2 Packet Types

| Type ID | Name | Data bytes | Total frame |
|---------|------|-----------|-------------|
| 0x01 | DateTime | 6 | 8 |
| 0x02 | RawBatteryAndThermometer | 4 | 6 |
| 0x03 | CalBatteryAndThermometer | 4 | 6 |
| 0x04 | RawInertialAndMagnetic | 18 | 20 |
| 0x05 | CalInertialAndMagnetic | 18 | 20 |
| 0x06 | Quaternion | 8 | 10 |
| 0x07 | DigitalIO | 1 | 3 |

Unrecognised packet type IDs: discard the byte and resync.

### 3.3 Data Encoding — All Values Are Big-Endian int16_t

Every multi-byte field is a **signed 16-bit big-endian integer** scaled by a
fixed-point factor. There are no IEEE 754 floats on the wire.

Helper function (define once in `XIMUSensor.cpp`):

```cpp
inline int16_t readInt16BE(const uint8_t* p) {
    return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}
```

### 3.4 Packet Decoding Details

#### 0x01 — DateTime
```
data[0] = year  (0–99, add 2000)
data[1] = month (1–12)
data[2] = day   (1–31)
data[3] = hour  (0–23)
data[4] = min   (0–59)
data[5] = sec   (0–59)
```
Store as a `std::string` formatted as `"YYYY-MM-DD HH:MM:SS"`. Display in UI.

#### 0x02 — RawBatteryAndThermometer
```
data[0..1]  = raw battery ADC count  (int16 BE)
data[2..3]  = raw thermometer count  (int16 BE)
```
Not needed for display; ignore or store raw values for debugging.

#### 0x03 — CalBatteryAndThermometer
```
data[0..1]  = battery_raw  (int16 BE)  →  volts   = battery_raw / 100.0f
data[2..3]  = therm_raw    (int16 BE)  →  celsius = therm_raw   / 100.0f
```
Use these for the battery and temperature display.

#### 0x04 — RawInertialAndMagnetic
```
data[0..1]   gx_raw   data[2..3]   gy_raw   data[4..5]   gz_raw
data[6..7]   ax_raw   data[8..9]   ay_raw   data[10..11] az_raw
data[12..13] mx_raw   data[14..15] my_raw   data[16..17] mz_raw
```
All int16 BE. Not converted — store as raw integers if needed, skip for primary display.

#### 0x05 — CalInertialAndMagnetic
```
data[0..1]   ax   data[2..3]   ay   data[4..5]   az
data[6..7]   gx   data[8..9]   gy   data[10..11] gz
data[12..13] mx   data[14..15] my   data[16..17] mz
```
All int16 BE.

Scale factors:
```
accel (g)     = int16 / 2048.0f       // ADXL345 ±16 g range
gyro  (deg/s) = int16 / 16.384f       // ITG-3200 ±2000 dps range
mag   (mGauss)= int16 / 10.0f         // HMC5883L, output in milli-Gauss
```

#### 0x06 — Quaternion
```
data[0..1]  q0 (w)
data[2..3]  q1 (x)
data[4..5]  q2 (y)
data[6..7]  q3 (z)
```
All int16 BE. Scale: `component = int16 / 32768.0f` (result is normalised).

This is the **primary orientation source**. Quaternion output is in the
x-IMU NED frame (see §4 for coordinate transform to OpenGL).

---

## 4. Coordinate System Transform (NED → OpenGL)

The x-IMU follows **NED** (North-East-Down):

| x-IMU axis | Direction |
|-----------|-----------|
| +X | Forward / North |
| +Y | Right   / East  |
| +Z | Down             |

OpenGL uses **Y-up right-handed**:

| OpenGL axis | Direction |
|------------|-----------|
| +X | Right |
| +Y | Up |
| -Z | Forward (into scene) |

Basis mapping from NED to OpenGL:

```
NED +X (forward) → OpenGL -Z
NED +Y (right)   → OpenGL +X
NED +Z (down)    → OpenGL -Y
```

Express this as a constant **basis quaternion** `Q_basis` applied **once** to
convert the incoming x-IMU quaternion `q_ned` into an OpenGL quaternion
`q_gl`:

```cpp
// Rotation that maps NED to OpenGL Y-up:
//   Rotate +90° around X to lift the Z-down axis into -Y.
//   The exact value is: glm::angleAxis(glm::radians(90.0f), glm::vec3(1,0,0))
//   but expressed inline for clarity.
static const glm::quat kNedToGl =
    glm::normalize(glm::angleAxis(glm::radians(90.0f), glm::vec3(1.0f, 0.0f, 0.0f)));

glm::quat xImuQuatToGl(float q0, float q1, float q2, float q3) {
    glm::quat q_ned(q0, q1, q2, q3);   // GLM stores (w,x,y,z)
    return glm::normalize(kNedToGl * q_ned);
}
```

Replace `witMotionQuat()` in `main.cpp` with `xImuQuatToGl()`.
Keep the `invertRoll / invertPitch / invertYaw` head-sensor mode logic by
negating the appropriate input quaternion component before the basis transform.

---

## 5. New File: `XIMUSensor.h`

Replace `IMUSensor.h` with `XIMUSensor.h`. The public API must be identical
so that `main.cpp` only needs minimal changes (rename the type).

```cpp
#pragma once
#include "SerialPort.h"
#include <atomic>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

class XIMUSensor {
public:
    struct Snapshot {
        // Inertial (from packet 0x05)
        bool  hasAcc   = false;
        bool  hasGyro  = false;
        bool  hasMag   = false;
        float accX  = 0, accY  = 0, accZ  = 0;    // g
        float gyroX = 0, gyroY = 0, gyroZ = 0;    // deg/s
        float magX  = 0, magY  = 0, magZ  = 0;    // mGauss

        // Orientation (from packet 0x06)
        bool  hasQuat = false;
        float qw = 1, qx = 0, qy = 0, qz = 0;    // normalised

        // Euler angles derived from quaternion (computed, not received)
        // — retained for compass compatibility
        bool  hasAngle = false;
        float angX = 0, angY = 0, angZ = 0;       // roll, pitch, yaw in deg

        // Battery & temperature (from packet 0x03)
        bool  hasBattery = false;
        float batteryV   = 0;                      // volts
        float temp       = 0;                      // celsius

        // Device time (from packet 0x01)
        bool        hasDateTime = false;
        std::string dateTimeStr;                   // "YYYY-MM-DD HH:MM:SS"
    };

    XIMUSensor();
    ~XIMUSensor();

    XIMUSensor(const XIMUSensor&) = delete;
    XIMUSensor& operator=(const XIMUSensor&) = delete;

    bool open(const std::string& port, int baud, std::string& err);
    void close();
    bool isOpen() const { return running_.load(); }

    Snapshot latest() const;

    uint64_t rawByteCount() const { return rawBytes_.load(); }
    uint64_t frameCount()   const { return frames_.load();   }

    // CSV recording
    bool startRecording(const std::string& path, std::string& err);
    void stopRecording();
    bool     recording()   const;
    uint64_t sampleCount() const { return samples_.load(); }

    // Zero current Euler/quat-derived yaw so the model resets to identity
    void zeroAngles();
    void getAngleOffsets(float& ox, float& oy, float& oz) const;

private:
    void readerLoop();
    void parseBuffer();
    bool dispatchFrame(uint8_t type, const uint8_t* data, int dataLen);
    void writeCsvRow(const Snapshot& s);
    void computeEulerFromQuat(Snapshot& s);

    // Packet-length table: index = type id, value = data bytes (0 = unknown)
    static int packetDataLen(uint8_t type);

    SerialPort            port_;
    std::thread           reader_;
    std::atomic<bool>     running_{false};

    mutable std::mutex    stateMutex_;
    Snapshot              latest_;
    float                 offsetX_ = 0, offsetY_ = 0, offsetZ_ = 0;

    std::atomic<uint64_t> rawBytes_{0};
    std::atomic<uint64_t> frames_{0};
    std::atomic<uint64_t> samples_{0};

    std::vector<uint8_t>  buffer_;

    mutable std::mutex    csvMutex_;
    std::ofstream         csv_;
    std::string           csvPath_;
};
```

---

## 6. New File: `XIMUSensor.cpp`

Full implementation. The structure mirrors `IMUSensor.cpp` exactly; only the
frame-parsing logic changes.

### 6.1 Helpers (anonymous namespace)

```cpp
namespace {

inline int16_t readInt16BE(const uint8_t* p) {
    return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

// Compute XOR checksum of all bytes in [begin, end).
uint8_t xorChecksum(const uint8_t* begin, const uint8_t* end) {
    uint8_t cs = 0;
    for (const uint8_t* p = begin; p != end; ++p) cs ^= *p;
    return cs;
}

// Convert normalised quaternion (w,x,y,z) to Euler angles (roll, pitch, yaw)
// in degrees. ZYX intrinsic rotation order (yaw → pitch → roll).
void quatToEulerDeg(float w, float x, float y, float z,
                    float& roll, float& pitch, float& yaw) {
    // Roll (around x)
    float sinr_cosp = 2.0f * (w * x + y * z);
    float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
    roll = std::atan2(sinr_cosp, cosr_cosp) * (180.0f / 3.14159265f);
    // Pitch (around y)
    float sinp = 2.0f * (w * y - z * x);
    if (std::abs(sinp) >= 1.0f)
        pitch = std::copysign(90.0f, sinp);
    else
        pitch = std::asin(sinp) * (180.0f / 3.14159265f);
    // Yaw (around z)
    float siny_cosp = 2.0f * (w * z + x * y);
    float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    yaw = std::atan2(siny_cosp, cosy_cosp) * (180.0f / 3.14159265f);
}

}  // namespace
```

### 6.2 `packetDataLen()` — static method

```cpp
int XIMUSensor::packetDataLen(uint8_t type) {
    switch (type) {
        case 0x01: return 6;
        case 0x02: return 4;
        case 0x03: return 4;
        case 0x04: return 18;
        case 0x05: return 18;
        case 0x06: return 8;
        case 0x07: return 1;
        default:   return -1;  // unknown
    }
}
```

### 6.3 Parser: `parseBuffer()`

The x-IMU has **no start byte**. The parser must:
1. Read `buffer_[0]` as a candidate packet type.
2. Look up `dataLen = packetDataLen(buffer_[0])`.
3. If unknown (`-1`): discard `buffer_[0]`, continue.
4. If `buffer_.size() < 1 + dataLen + 1`: not enough bytes yet, return.
5. Compute XOR checksum of `buffer_[0]` through `buffer_[dataLen]` (inclusive).
6. Compare with `buffer_[dataLen + 1]`.
7. If mismatch: discard `buffer_[0]`, continue (byte-by-byte resync).
8. If match: call `dispatchFrame(type, data_ptr, dataLen)`, erase the frame.

```cpp
void XIMUSensor::parseBuffer() {
    bool anyUpdate = false;
    while (!buffer_.empty()) {
        uint8_t type = buffer_[0];
        int dataLen  = packetDataLen(type);
        if (dataLen < 0) {
            buffer_.erase(buffer_.begin());
            continue;
        }
        int frameLen = 1 + dataLen + 1;  // type + data + checksum
        if (static_cast<int>(buffer_.size()) < frameLen) break;

        uint8_t expected = xorChecksum(buffer_.data(), buffer_.data() + 1 + dataLen);
        uint8_t got      = buffer_[1 + dataLen];
        if (expected != got) {
            buffer_.erase(buffer_.begin());  // bad checksum — try next byte
            continue;
        }
        // Valid frame
        if (dispatchFrame(type, buffer_.data() + 1, dataLen)) {
            anyUpdate = true;
        }
        buffer_.erase(buffer_.begin(), buffer_.begin() + frameLen);
        frames_.fetch_add(1);
    }
    if (anyUpdate) {
        Snapshot copy;
        {
            std::lock_guard<std::mutex> lock(stateMutex_);
            copy = latest_;
        }
        writeCsvRow(copy);
    }
}
```

### 6.4 `dispatchFrame()`

```cpp
bool XIMUSensor::dispatchFrame(uint8_t type, const uint8_t* data, int /*len*/) {
    std::lock_guard<std::mutex> lock(stateMutex_);
    switch (type) {

    case 0x01: {  // DateTime
        int year  = 2000 + data[0];
        int month = data[1], day  = data[2];
        int hour  = data[3], min  = data[4], sec = data[5];
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d",
                      year, month, day, hour, min, sec);
        latest_.dateTimeStr = buf;
        latest_.hasDateTime = true;
        return true;
    }

    case 0x03: {  // CalBatteryAndThermometer
        latest_.batteryV = readInt16BE(data    ) / 100.0f;
        latest_.temp     = readInt16BE(data + 2) / 100.0f;
        latest_.hasBattery = true;
        return true;
    }

    case 0x05: {  // CalInertialAndMagnetic
        latest_.accX  = readInt16BE(data     ) / 2048.0f;
        latest_.accY  = readInt16BE(data +  2) / 2048.0f;
        latest_.accZ  = readInt16BE(data +  4) / 2048.0f;
        latest_.gyroX = readInt16BE(data +  6) / 16.384f;
        latest_.gyroY = readInt16BE(data +  8) / 16.384f;
        latest_.gyroZ = readInt16BE(data + 10) / 16.384f;
        latest_.magX  = readInt16BE(data + 12) / 10.0f;
        latest_.magY  = readInt16BE(data + 14) / 10.0f;
        latest_.magZ  = readInt16BE(data + 16) / 10.0f;
        latest_.hasAcc  = true;
        latest_.hasGyro = true;
        latest_.hasMag  = true;
        return true;
    }

    case 0x06: {  // Quaternion
        latest_.qw = readInt16BE(data    ) / 32768.0f;
        latest_.qx = readInt16BE(data + 2) / 32768.0f;
        latest_.qy = readInt16BE(data + 4) / 32768.0f;
        latest_.qz = readInt16BE(data + 6) / 32768.0f;
        latest_.hasQuat = true;
        // Derive Euler angles for compass and zero-offset logic
        quatToEulerDeg(latest_.qw, latest_.qx, latest_.qy, latest_.qz,
                       latest_.angX, latest_.angY, latest_.angZ);
        latest_.hasAngle = true;
        return true;
    }

    default:
        return false;
    }
}
```

### 6.5 `zeroAngles()` and `getAngleOffsets()`

Same logic as `IMUSensor.cpp` — store offset of current `angZ` (yaw) so the
renderer resets to identity. Copy the implementation verbatim.

### 6.6 CSV Recording

CSV header for x-IMU:

```cpp
csv_ << "timestamp,AccX,AccY,AccZ,GyroX,GyroY,GyroZ,MagX,MagY,MagZ,"
        "Qw,Qx,Qy,Qz,Roll,Pitch,Yaw,BatteryV,Temp\n";
```

Write a row every time `anyUpdate == true` in `parseBuffer()`, same pattern as
`IMUSensor.cpp::writeCsvRow()`.

### 6.7 `readerLoop()`

Identical to `IMUSensor.cpp::readerLoop()`. Copy it verbatim.

---

## 7. Compass Compatibility

`Compass` consumes an `IMUSensor::Snapshot`. Because we are replacing that
type, do **one** of the following (choose the simpler option):

**Option A (recommended):** Add a thin adapter at the call site in `main.cpp`:

```cpp
// Convert XIMUSensor::Snapshot → IMUSensor::Snapshot for Compass::update()
IMUSensor::Snapshot toImuSnap(const XIMUSensor::Snapshot& x) {
    IMUSensor::Snapshot s;
    s.hasAngle = x.hasAngle;
    s.angX = x.angX; s.angY = x.angY; s.angZ = x.angZ;
    s.hasMag  = x.hasMag;
    s.magX = x.magX; s.magY = x.magY; s.magZ = x.magZ;
    s.hasAcc  = x.hasAcc;
    s.accX = x.accX; s.accY = x.accY; s.accZ = x.accZ;
    return s;
}
```

Then call:
```cpp
app.compass.update(toImuSnap(snap));
```

Do **not** modify `Compass.h` or `Compass.cpp`.

---

## 8. Changes to `main.cpp`

Make these **surgical edits** only — do not restructure the file:

### 8.1 Includes

Replace:
```cpp
#include "IMUSensor.h"
```
With:
```cpp
#include "XIMUSensor.h"
#include "IMUSensor.h"   // kept for Compass::update() adapter type
```

### 8.2 Default Baud

Change `kDefaultBaud` from `9600` to `115200`:
```cpp
constexpr int kDefaultBaud = 115200;
```

### 8.3 AppState struct

Replace:
```cpp
IMUSensor sensor;
```
With:
```cpp
XIMUSensor sensor;
```

### 8.4 Quaternion conversion — replace `witMotionQuat()`

Delete the `witMotionQuat()` function and replace with:

```cpp
static const glm::quat kNedToGl =
    glm::normalize(glm::angleAxis(glm::radians(90.0f), glm::vec3(1.0f, 0.0f, 0.0f)));

inline glm::quat xImuQuatToGl(float qw, float qx, float qy, float qz,
                               bool invertRoll  = false,
                               bool invertPitch = false,
                               bool invertYaw   = false) {
    // Apply axis inversions before basis transform.
    // Negate the corresponding imaginary part to flip each body axis.
    if (invertRoll)  qx = -qx;
    if (invertPitch) qy = -qy;
    if (invertYaw)   qz = -qz;
    glm::quat q_ned(qw, qx, qy, qz);
    return glm::normalize(kNedToGl * q_ned);
}
```

### 8.5 Render loop — build target quaternion

Replace the `witMotionQuat(...)` call in the render loop with:

```cpp
auto snap = app.sensor.latest();

// Apply yaw-only offset (matches zeroAngles() logic)
float ox, oy, oz;
app.sensor.getAngleOffsets(ox, oy, oz);
// Offset is only meaningful for yaw; apply as a counter-rotation around Y.
glm::quat qOffset = glm::angleAxis(glm::radians(-oz), glm::vec3(0.0f, 1.0f, 0.0f));

const HeadSensorCfg& hc = app.headCfg;
glm::quat rawGl = xImuQuatToGl(snap.qw, snap.qx, snap.qy, snap.qz,
                                hc.enabled && hc.invertRoll,
                                hc.enabled && hc.invertPitch,
                                hc.enabled && hc.invertYaw);
app.targetQuat = glm::normalize(qOffset * rawGl);
```

> If `snap.hasQuat` is false, keep `app.targetQuat` unchanged (no packet yet).
> Wrap the block above in `if (snap.hasQuat) { ... }`.

### 8.6 Sensor readings panel — update `drawSensorPanel()`

The function currently takes `IMUSensor::Snapshot`. Change to
`XIMUSensor::Snapshot` and update field names. The displayed rows remain the
same (Accel / Gyro / Mag / Temp), but mag units are now **mGauss** not raw.

```cpp
void drawSensorPanel(const XIMUSensor::Snapshot& s) {
    // ... same layout, change unit string for mag from "raw" to "mGauss"
    if (s.hasMag)
        axisRow("Mag",   s.magX, s.magY, s.magZ, "mGauss");
    // temperature from battery packet:
    if (s.hasBattery)
        ImGui::Text("Temp     % .2f C", s.temp);
}
```

### 8.7 Remove GPS panel

Delete the functions `drawGpsPanel()` and the GPS `ImGui::Dummy` + call block
in the main loop. Do not touch any other panel.

### 8.8 Add Battery panel

Insert between the Link Stats panel and the Model panel:

```cpp
void drawBatteryPanel(const XIMUSensor::Snapshot& s) {
    ImGui::TextUnformatted("Battery");
    ImGui::Separator();
    if (s.hasBattery) {
        ImGui::Text("Voltage:  %.2f V", s.batteryV);
        // Colour-code: green above 3.7 V, yellow 3.4–3.7, red below 3.4
        float frac = std::clamp((s.batteryV - 3.2f) / (4.2f - 3.2f), 0.0f, 1.0f);
        ImVec4 barColor = frac > 0.5f
            ? ImVec4(0.25f, 0.85f, 0.35f, 1.0f)
            : frac > 0.2f
                ? ImVec4(0.95f, 0.80f, 0.20f, 1.0f)
                : ImVec4(0.90f, 0.30f, 0.25f, 1.0f);
        ImGui::PushStyleColor(ImGuiCol_PlotHistogram, barColor);
        ImGui::ProgressBar(frac, ImVec2(-FLT_MIN, 0));
        ImGui::PopStyleColor();
    } else {
        ImGui::TextDisabled("(waiting for data)");
    }
    if (s.hasDateTime) {
        ImGui::Spacing();
        ImGui::Text("Device time: %s", s.dateTimeStr.c_str());
    }
}
```

Add to sidebar loop after `drawStatsPanel`:
```cpp
ImGui::Dummy(ImVec2(0, 6));
drawBatteryPanel(app.sensor.latest());
```

### 8.9 Remove geocoder (no GPS)

Delete `drawLocationPanel()` and its sidebar call. Remove the
`#ifdef IMU3D_HAVE_GEOCODER` blocks from `AppState`. Keep `Geocoder.cpp`
in the tree but exclude it from the build (or leave the CMake optional
include — it simply won't link because `IMU3D_HAVE_GEOCODER` will not
be referenced in the new `main.cpp`).

### 8.10 Window title

Change:
```cpp
"IMU 3D Viewer"
```
To:
```cpp
"x-IMU 3D Viewer"
```

### 8.11 Compass adapter — call site

In the sidebar loop, replace:
```cpp
app.compass.update(app.sensor.latest());
```
with:
```cpp
app.compass.update(toImuSnap(app.sensor.latest()));
```

Put `toImuSnap()` at the top of the anonymous namespace in `main.cpp`, after
the includes.

---

## 9. CMakeLists.txt Changes

Add `XIMUSensor.cpp` to `IMU3D_SOURCES`. Remove nothing (the old
`IMUSensor.cpp` can remain compiled but is unused; alternatively drop it
to avoid confusion — Claude's choice).

```cmake
set(IMU3D_SOURCES
    src/main.cpp
    src/SerialPort.cpp
    src/XIMUSensor.cpp        # NEW — replaces IMUSensor.cpp for x-IMU
    src/IMUSensor.cpp         # kept for Compass adapter type (or remove if unused)
    src/Renderer.cpp
    src/ModelLoader.cpp
    src/Compass.cpp
)
```

If `IMUSensor.cpp` is removed, also remove it here.

Rename the output binary:
```cmake
project(ximu3d LANGUAGES C CXX)
...
add_executable(ximu3d ${IMU3D_SOURCES})
...
set_target_properties(ximu3d PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)
```

---

## 10. UI Layout After Changes

```
┌────────────────────────────────────────────────────────────┐
│ Sidebar (380 px)          │ 3-D viewport (remaining width) │
│  Serial connection        │                                │
│  Link stats               │   [GLB model or cube rotates   │
│  Battery / device time    │    in real time driven by the  │
│  3D model                 │    x-IMU quaternion stream]    │
│  Orientation / smoothing  │                                │
│  Recording                │                                │
│  Sensor readings          │                                │
│  Compass                  │                                │
└────────────────────────────────────────────────────────────┘
```

GPS and Location panels are removed. Battery / device time panel is new.
All other panels are identical.

---

## 11. CSV Output Format

The x-IMU recorder writes one row per update cycle:

```
timestamp,AccX,AccY,AccZ,GyroX,GyroY,GyroZ,MagX,MagY,MagZ,Qw,Qx,Qy,Qz,Roll,Pitch,Yaw,BatteryV,Temp
```

Units: accel in g, gyro in deg/s, mag in mGauss, quaternion normalised,
Euler in deg, battery in V, temp in °C. Empty cells when a field has not
arrived yet (same pattern as the original IMUSensor implementation).

---

## 12. Build Instructions (no changes needed)

```bash
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
cmake --build . -j$(nproc)
./bin/ximu3d
```

The binary auto-loads a GLB from the working directory (same candidates as
before: `1s_assembly_decoded.glb`, `1s_assembly.gltf`, `sun_tracker.glb`).
Drag-and-drop any `.glb` or `.gltf` file onto the window to load it.

---

## 13. Testing Checklist

After building, verify:

- [ ] App launches without crashing and shows a dark UI
- [ ] Scan Ports finds the x-IMU virtual COM port
- [ ] Connect at 115200 — status turns green
- [ ] Link stats shows rising frame count and byte count
- [ ] 3D model or cube rotates when the x-IMU is moved
- [ ] Sensor readings panel shows live accel/gyro/mag values
- [ ] Battery panel shows a voltage between 3.2 V and 4.2 V
- [ ] Compass panel shows a heading that tracks yaw
- [ ] Zero Orientation snaps the model to its default pose
- [ ] Recording writes a valid CSV file
- [ ] Dragging a `.glb` file onto the window loads it
- [ ] Head Sensor Mode inversion checkboxes flip model axes correctly
- [ ] App closes cleanly (no segfault, no resource leak)

---

## 14. Known x-IMU Quirks

1. **Packet rate:** The x-IMU defaults to ~50 Hz for all packet types.
   Quaternion and CalInertial packets arrive at the same rate. No throttling
   needed.

2. **Re-sync:** When connecting mid-stream the first few bytes may be partial
   frames. The byte-by-byte resync in `parseBuffer()` handles this correctly.

3. **Checksum collisions:** It is theoretically possible for garbage bytes to
   accidentally satisfy the XOR checksum. If the 3D model jitters during
   initial connect, add a secondary sanity check: `|qw| + |qx| + |qy| + |qz|`
   should be between 0.99 and 1.01. Discard quaternion frames that fail this.
   ```cpp
   float norm = std::abs(qw) + std::abs(qx) + std::abs(qy) + std::abs(qz);
   if (norm < 0.99f || norm > 1.01f) return false;
   ```

4. **Bluetooth vs USB:** The same serial protocol runs over both. No code
   change needed; only the port name differs (`/dev/tty.XIMU-*` on macOS,
   `COMx` on Windows).

5. **x-IMU3 is different:** x-io also makes an x-IMU3 (newer). It uses a
   completely different protocol (binary over UDP/TCP/USB with a different
   packet structure). This spec is for the **original x-IMU only**.

---

## 15. File Tree After Implementation

```
src/
├── main.cpp           ← edited (§8)
├── XIMUSensor.h       ← NEW (§5)
├── XIMUSensor.cpp     ← NEW (§6)
├── IMUSensor.h        ← kept (Compass adapter type)
├── IMUSensor.cpp      ← kept (or removed if not needed)
├── SerialPort.h       ← unchanged
├── SerialPort.cpp     ← unchanged
├── Renderer.h         ← unchanged
├── Renderer.cpp       ← unchanged
├── ModelLoader.h      ← unchanged
├── ModelLoader.cpp    ← unchanged
├── Compass.h          ← unchanged
└── Compass.cpp        ← unchanged
CMakeLists.txt         ← edited (§9)
```

---

*End of specification. Implement in the order: XIMUSensor.h → XIMUSensor.cpp →
main.cpp edits → CMakeLists.txt. Build and verify the checklist in §13.*
