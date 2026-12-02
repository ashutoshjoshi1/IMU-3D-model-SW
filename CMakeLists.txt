cmake_minimum_required(VERSION 3.20)
project(imu3d LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(MSVC)
    add_compile_options(/W4 /permissive-)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include(FetchContent)
set(FETCHCONTENT_QUIET OFF)

# ---------- GLFW ----------
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    glfw
    GIT_REPOSITORY https://github.com/glfw/glfw.git
    GIT_TAG        3.4
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(glfw)

# ---------- glm ----------
FetchContent_Declare(
    glm
    GIT_REPOSITORY https://github.com/g-truc/glm.git
    GIT_TAG        1.0.1
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(glm)

# ---------- GLAD2 (OpenGL 3.3 core loader) ----------
FetchContent_Declare(
    glad
    GIT_REPOSITORY https://github.com/Dav1dde/glad.git
    GIT_TAG        v2.0.6
    GIT_SHALLOW    TRUE
    SOURCE_SUBDIR  cmake
)
FetchContent_MakeAvailable(glad)
glad_add_library(glad_gl_core_33 REPRODUCIBLE API gl:core=3.3)

# ---------- tinygltf (GLB / glTF loader) ----------
set(TINYGLTF_HEADER_ONLY          OFF CACHE INTERNAL "" FORCE)
set(TINYGLTF_INSTALL              OFF CACHE INTERNAL "" FORCE)
set(TINYGLTF_BUILD_LOADER_EXAMPLE OFF CACHE INTERNAL "" FORCE)
set(TINYGLTF_BUILD_GL_EXAMPLES    OFF CACHE INTERNAL "" FORCE)
set(TINYGLTF_BUILD_VALIDATOR_EXAMPLE OFF CACHE INTERNAL "" FORCE)
set(TINYGLTF_BUILD_BUILDER_EXAMPLE   OFF CACHE INTERNAL "" FORCE)
FetchContent_Declare(
    tinygltf
    GIT_REPOSITORY https://github.com/syoyo/tinygltf.git
    GIT_TAG        v2.9.3
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(tinygltf)

# ---------- Dear ImGui ----------
FetchContent_Declare(
    imgui
    GIT_REPOSITORY https://github.com/ocornut/imgui.git
    GIT_TAG        v1.91.5
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(imgui)

add_library(imgui STATIC
    ${imgui_SOURCE_DIR}/imgui.cpp
    ${imgui_SOURCE_DIR}/imgui_draw.cpp
    ${imgui_SOURCE_DIR}/imgui_tables.cpp
    ${imgui_SOURCE_DIR}/imgui_widgets.cpp
    ${imgui_SOURCE_DIR}/imgui_demo.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
    ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)
target_include_directories(imgui PUBLIC
    ${imgui_SOURCE_DIR}
    ${imgui_SOURCE_DIR}/backends
)
target_compile_definitions(imgui PUBLIC IMGUI_IMPL_OPENGL_LOADER_GLAD2)
target_link_libraries(imgui PUBLIC glfw glad_gl_core_33)

# ---------- optional reverse geocoding (libcurl + nlohmann/json) ----------
find_package(CURL QUIET)

if(CURL_FOUND)
    FetchContent_Declare(
        nlohmann_json
        GIT_REPOSITORY https://github.com/nlohmann/json.git
        GIT_TAG        v3.11.3
        GIT_SHALLOW    TRUE
    )
    set(JSON_BuildTests     OFF CACHE INTERNAL "" FORCE)
    set(JSON_Install        OFF CACHE INTERNAL "" FORCE)
    FetchContent_MakeAvailable(nlohmann_json)
    message(STATUS "Reverse geocoding enabled (libcurl ${CURL_VERSION_STRING})")
else()
    message(STATUS "libcurl not found — reverse geocoding disabled")
endif()

# ---------- embedded UI fonts (Archivo, Inter, IBM Plex Mono; SIL OFL) ----------
# Compiled into the executable so it runs without font files beside it.
file(GLOB IMU3D_FONT_FILES CONFIGURE_DEPENDS "${CMAKE_SOURCE_DIR}/assets/fonts/*.ttf")
set(IMU3D_FONTS_CPP "${CMAKE_BINARY_DIR}/generated/EmbeddedFonts.cpp")
add_custom_command(
    OUTPUT  "${IMU3D_FONTS_CPP}"
    COMMAND "${CMAKE_COMMAND}"
            "-DFONT_DIR=${CMAKE_SOURCE_DIR}/assets/fonts"
            "-DOUT=${IMU3D_FONTS_CPP}"
            -P "${CMAKE_SOURCE_DIR}/cmake/EmbedFonts.cmake"
    DEPENDS ${IMU3D_FONT_FILES} "${CMAKE_SOURCE_DIR}/cmake/EmbedFonts.cmake"
    COMMENT "Embedding UI fonts"
    VERBATIM
)

# ---------- application ----------
set(IMU3D_SOURCES
    src/main.cpp
    src/SerialPort.cpp
    src/IMUSensor.cpp
    src/Renderer.cpp
    src/ModelLoader.cpp
    src/Compass.cpp
    src/Theme.cpp
    "${IMU3D_FONTS_CPP}"
)
if(CURL_FOUND)
    list(APPEND IMU3D_SOURCES src/Geocoder.cpp)
endif()

add_executable(imu3d ${IMU3D_SOURCES})
target_include_directories(imu3d PRIVATE src)
if(MSVC)
    # Sources hold UTF-8 literals (degree sign, dashes); read them as UTF-8.
    target_compile_options(imu3d PRIVATE /utf-8)
endif()
target_link_libraries(imu3d PRIVATE
    glfw
    glm::glm
    glad_gl_core_33
    imgui
    tinygltf
)
if(CURL_FOUND)
    target_link_libraries(imu3d PRIVATE CURL::libcurl nlohmann_json::nlohmann_json)
    target_compile_definitions(imu3d PRIVATE IMU3D_HAVE_GEOCODER=1)
endif()

if(WIN32)
    target_link_libraries(imu3d PRIVATE opengl32)
elseif(APPLE)
    find_package(OpenGL REQUIRED)
    target_link_libraries(imu3d PRIVATE OpenGL::GL "-framework IOKit" "-framework CoreFoundation")
else()
    find_package(OpenGL REQUIRED)
    target_link_libraries(imu3d PRIVATE OpenGL::GL pthread)
endif()

set_target_properties(imu3d PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)
