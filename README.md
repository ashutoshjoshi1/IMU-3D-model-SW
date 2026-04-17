# IMU 3D Viewer

Cross-platform C++ application that talks to a WitMotion JY901 / JY901S IMU over
a serial port (9600 baud by default), streams its telemetry, and drives a live
3D cube in an OpenGL viewport. Mirrors the frame parser logic from
[`imu_sensor.py`](imu_sensor.py).

## Features
- Native serial I/O on Windows, macOS, and Linux (no external runtime deps)
- Background reader thread with checksum-validated 11-byte frame parser
  (packet types 0x51 / 0x52 / 0x53 / 0x54)
- Live OpenGL 3.3 viewport rendering a cube (or any user-loaded `.glb` /
  `.gltf` mesh) and RGB axis triad
- Euler angles → quaternion → model matrix (no gimbal surprises near ±90°)
- Port scan, baud select, connect / disconnect
- CSV recording (adds GPS columns to the original Python schema)
- `Zero orientation` button to calibrate the rest pose
- Link stats (raw bytes, frames, frames/sec)
- **GPS** — parses WitMotion packets `0x57` (lon/lat), `0x58`
  (altitude / course / ground speed), `0x5A` (satellites + PDOP/HDOP/VDOP)
- **Reverse geocoding** (optional) — one-click lookup that resolves the
  current fix to street / city / state / country via OpenStreetMap Nominatim

## Build

### Prerequisites
- CMake ≥ 3.20
- C++17 compiler (MSVC 2019+, clang 11+, gcc 9+)
- OpenGL 3.3 capable GPU
- Internet access on first configure (CMake `FetchContent` pulls GLFW, GLAD,
  GLM, Dear ImGui, and — if libcurl is present — `nlohmann/json`)
- Optional: `libcurl` development headers. macOS ships them; on Debian/Ubuntu
  `sudo apt install libcurl4-openssl-dev`. Without libcurl the app still builds
  and runs, just without the reverse-geocoding button.

### macOS / Linux
```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/bin/imu3d
```

### Windows (Visual Studio)
```bat
cmake -S . -B build -G "Visual Studio 17 2022"
cmake --build build --config Release
build\bin\Release\imu3d.exe
```

## Usage

1. Plug the JY901 USB-UART bridge into the host.
2. Click **Scan ports**, pick the device (`COMx`, `/dev/cu.usbserial-*`,
   `/dev/ttyUSB*`).
3. Confirm the baud rate matches the sensor (9600 is factory default).
4. Press **Connect**. The cube starts tracking the sensor's orientation.
5. Press **Zero orientation** to make the current pose the rest pose.
6. Press **Start recording** to dump a timestamped CSV alongside the binary.

## Project layout
```
CMakeLists.txt          # FetchContent wiring + targets
src/
  main.cpp              # GLFW + ImGui shell, panels, render loop
  Renderer.{h,cpp}      # Offscreen FBO, cube + axes + model, shader program
  ModelLoader.{h,cpp}   # glTF/GLB scene graph → vertex/index buffers
  IMUSensor.{h,cpp}     # Reader thread, JY901 frame parser, CSV writer
  SerialPort.{h,cpp}    # Cross-platform serial wrapper (Win32 + POSIX)
imu_sensor.py           # Original Python reference implementation
```

## Loading a custom 3D model
The app ships with a default colored cube, but any binary-glTF (`.glb`) or
text glTF (`.gltf`) file can be dropped in at runtime:

- **Drag and drop** a `.glb` or `.gltf` file onto the window, **or**
- Paste its path into the **3D model** panel and press **Load** / Enter.
- Use **Reset to cube** to return to the default mesh.

The loader flattens the default scene's node graph into a single vertex / index
buffer, bakes node transforms into world-space positions, and normalizes the
bounds so any mesh fits the viewport. Missing vertex normals are synthesized
from triangle faces; missing vertex colors fall back to the primitive's PBR
`baseColorFactor`. Textures are intentionally skipped — this is a visualizer
for orientation, not a full PBR renderer.

The IMU rotation is applied on top of that normalization, so the loaded mesh
tracks the sensor exactly the way the cube does.

## Troubleshooting

- **No ports listed on macOS** — make sure the USB-UART driver (CH34x, CP210x,
  FTDI) is installed and the device enumerates under `/dev/cu.usbserial-*`.
- **`Permission denied` on Linux** — add your user to the `dialout` group or
  `chmod` the device node.
- **Cube is frozen** — confirm the JY901 is configured to output the angle
  frame (0x53). In WitMotion's config tool enable at least the Angle packet.
