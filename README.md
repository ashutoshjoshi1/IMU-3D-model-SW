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
- **Simulation mode** — a synthetic JY901 stream for working without hardware
- **PanPilot-styled interface** — light and dark themes, fonts compiled into
  the executable

## Build

### Prerequisites
- CMake ≥ 3.20
- C++17 compiler (MSVC 2019+, clang 11+, gcc 9+)
- OpenGL 3.3 capable GPU
- Internet access on first configure (CMake `FetchContent` pulls GLFW, GLAD,
  GLM, Dear ImGui, and — if libcurl is present — `nlohmann/json`)
- Python 3 with `jinja2`, which GLAD2's code generator needs at build time.
  If your Python lacks it, a build-local venv keeps it out of the global one:
  ```bash
  python -m venv build/pyenv
  build/pyenv/bin/python -m pip install jinja2          # Windows: build\pyenv\Scripts\python.exe
  cmake -S . -B build -DPython_EXECUTABLE=build/pyenv/bin/python
  ```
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
6. Press **Start recording** to dump a timestamped CSV into the working folder.

### Without hardware: simulation
Press **Simulate (no hardware)** in the Connection card, or start with
`imu3d --simulate`. The simulator emits real, checksummed WitMotion frames
(0x51–0x54 at 50 Hz, GPS 0x57/0x58/0x5A at 1 Hz) and feeds them through the same
parser as a serial port, so recording, the compass and the 3D view all behave as
they would with a sensor:

- yaw turns continuously at 15°/s, pitch swings ±25°, roll ±15°
- gyro, accelerometer and magnetometer are physically consistent with that
  motion, so the magnetometer and IMU-yaw compass sources agree
- GPS walks a 20 m circle around a fixed demo point

The header pill and Connection chip read **Simulation** (amber) so synthetic
data is never mistaken for a live link.

### Command-line flags
| Flag | Effect |
|------|--------|
| `--simulate`, `--sim` | Start the synthetic stream at launch |
| `--light` / `--dark` | Start in the light or dark theme (default dark) |

## Interface
The layout and visual language follow the PanPilot design system, implemented
self-contained in `src/Theme.{h,cpp}`. Nothing links to PanPilot.

- **Header band** — the viewer's mark and name, sensor, link, stream rate and
  heading at a glance, the theme switch, and one status pill
- **Left column** — Connection, Orientation, 3D model, Recording
- **Centre** — the 3D view
- **Right column** — Attitude tiles, Compass, Sensors table, GPS

Colour carries state only (green running, amber busy or simulated, red
failed), and state is always a dot plus a word. Archivo is used for titles,
Inter for text and IBM Plex Mono for readings. The fonts live in `assets/fonts`
under the SIL Open Font License (licence files alongside) and are compiled into
the executable by `cmake/EmbedFonts.cmake`, so nothing needs installing. The
UI scales with the monitor's display scaling.

## Project layout
```
CMakeLists.txt          # FetchContent wiring + targets
cmake/EmbedFonts.cmake  # Compiles assets/fonts/*.ttf into the executable
assets/fonts/           # Archivo, Inter, IBM Plex Mono (SIL OFL)
src/
  main.cpp              # GLFW + ImGui shell, cards, render loop
  Theme.{h,cpp}         # PanPilot tokens, type, cards, chips, tiles
  Renderer.{h,cpp}      # Offscreen FBO, cube + axes + model, shader program
  ModelLoader.{h,cpp}   # glTF/GLB scene graph → vertex/index buffers
  IMUSensor.{h,cpp}     # Reader thread, JY901 frame parser, simulator, CSV writer
  Compass.{h,cpp}       # Tilt-compensated heading, calibration
  SerialPort.{h,cpp}    # Cross-platform serial wrapper (Win32 + POSIX)
imu_sensor.py           # Original Python reference implementation
```

## Loading a custom 3D model
The app ships with a default colored cube, but any binary-glTF (`.glb`) or
text glTF (`.gltf`) file can be dropped in at runtime:

- **Drag and drop** a `.glb` or `.gltf` file onto the window, **or**
- Paste its path into the **3D model** card and press **Load** / Enter.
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
