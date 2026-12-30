cmake_minimum_required(VERSION 3.16)
cmake_policy(SET CMP0091 NEW)
project(sadim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Static CRT on MSVC (both Debug /MTd and Release /MT) so the release folder does
# not require the VC++ redistributable. MinGW development builds are unaffected.
if(MSVC)
  set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

# ---------------------------------------------------------------------------
# Vendored dependencies (third_party/)
#   - GLM   : header-only math library
#   - GLEW  : prebuilt x64 (headers + glew32.dll + import lib)
#   - GLFW  : prebuilt 3.4 Windows binary (headers + MinGW import lib + dll)
# ---------------------------------------------------------------------------
set(THIRD_PARTY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party")

# GLM's glm.hpp lives at third_party/glm/glm.hpp, so the include dir is
# the parent (third_party) to resolve <glm/glm.hpp>.
set(GLM_INCLUDE_DIR  "${THIRD_PARTY_DIR}")
set(GLEW_INCLUDE_DIR "${THIRD_PARTY_DIR}/glew/include")
set(GLFW_INCLUDE_DIR "${THIRD_PARTY_DIR}/glfw/include")

set(GLFW_DLL    "${THIRD_PARTY_DIR}/glfw/bin/glfw3.dll")
set(GLEW_DLL    "${THIRD_PARTY_DIR}/glew/bin/glew32.dll")

# Each library ships/needs a different import lib per toolchain:
#   GLFW : glfw3dll.lib (MSVC) vs libglfw3dll.a (MinGW)
#   GLEW : glew32.lib (MSVC, vendored) vs libglew32.a (MinGW, generated
#          from glew32.dll with dlltool)
if(MSVC)
  set(GLFW_IMPLIB "${THIRD_PARTY_DIR}/glfw/lib/glfw3dll.lib")
  set(GLEW_IMPLIB "${THIRD_PARTY_DIR}/glew/lib/glew32.lib")
else()
  set(GLFW_IMPLIB "${THIRD_PARTY_DIR}/glfw/lib/libglfw3dll.a")
  set(GLEW_IMPLIB "${THIRD_PARTY_DIR}/glew/lib/libglew32.a")
endif()

foreach(_f
    "${GLM_INCLUDE_DIR}/glm/glm.hpp"
    "${GLEW_INCLUDE_DIR}/GL/glew.h"
    "${GLFW_INCLUDE_DIR}/GLFW/glfw3.h"
    "${GLFW_IMPLIB}"
    "${GLFW_DLL}"
    "${GLEW_IMPLIB}"
    "${GLEW_DLL}")
  if(NOT EXISTS "${_f}")
    message(FATAL_ERROR "Missing vendored dependency: ${_f}\n"
                        "Restore the third_party/ folder (see the project README).")
  endif()
endforeach()

if(WIN32)
  set(PLATFORM_LIBS opengl32 gdi32 user32 shell32)
else()
  find_package(OpenGL REQUIRED)
  set(PLATFORM_LIBS ${OPENGL_LIBRARIES})
endif()

# GL-free core: logging, path resolution and the Newtonian physics engine.
# Shared by the app and every headless test target.
add_library(sadim_core STATIC
  src/core/logger.cpp
  src/core/paths.cpp
  src/physics/world.cpp
  src/physics/scene.cpp
  src/physics/barnes_hut.cpp
  src/physics/diagnostics.cpp
  src/physics/orbital_elements.cpp
  src/physics/experiment.cpp
  src/physics/replay.cpp)
target_include_directories(sadim_core PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/src"
  ${GLM_INCLUDE_DIR})
target_compile_options(sadim_core PUBLIC $<$<CXX_COMPILER_ID:MSVC>:/utf-8>)
if(WIN32)
  target_link_libraries(sadim_core PUBLIC shell32)
endif()

add_executable(sadim
  src/app/main.cpp
  src/render/renderer.cpp
  src/render/mesh.cpp
  src/render/grid.cpp
  src/app/input.cpp
  src/app/event_queue.cpp
  src/ui/theme.cpp
  src/ui/fonts.cpp
  src/ui/gl_state.cpp
  src/ui/plots.cpp
  src/ui/ui.cpp
  ${THIRD_PARTY_DIR}/imgui/imgui.cpp
  ${THIRD_PARTY_DIR}/imgui/imgui_draw.cpp
  ${THIRD_PARTY_DIR}/imgui/imgui_tables.cpp
  ${THIRD_PARTY_DIR}/imgui/imgui_widgets.cpp
  ${THIRD_PARTY_DIR}/imgui/backends/imgui_impl_glfw.cpp
  ${THIRD_PARTY_DIR}/imgui/backends/imgui_impl_opengl3.cpp
  ${THIRD_PARTY_DIR}/implot/implot.cpp
  ${THIRD_PARTY_DIR}/implot/implot_items.cpp)
target_include_directories(sadim PRIVATE
  ${GLEW_INCLUDE_DIR}
  ${GLFW_INCLUDE_DIR}
  "${THIRD_PARTY_DIR}/imgui"
  "${THIRD_PARTY_DIR}/imgui/backends"
  "${THIRD_PARTY_DIR}/implot")
target_link_libraries(sadim PRIVATE
  sadim_core
  ${GLFW_IMPLIB}
  ${GLEW_IMPLIB}
  ${PLATFORM_LIBS})

# Windowed subsystem: no console on double-click. /ENTRY:mainCRTStartup lets the
# existing int main() be the entry point under MSVC's /SUBSYSTEM:WINDOWS; MinGW
# resolves mainCRTStartup for -mwindows on its own.
set_target_properties(sadim PROPERTIES WIN32_EXECUTABLE TRUE)
if(MSVC)
  target_link_options(sadim PRIVATE /ENTRY:mainCRTStartup)
endif()

add_custom_command(TARGET sadim POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${GLFW_DLL}" "${GLEW_DLL}"
    "$<TARGET_FILE_DIR:sadim>"
  COMMAND ${CMAKE_COMMAND} -E copy_directory
    "${THIRD_PARTY_DIR}/fonts" "$<TARGET_FILE_DIR:sadim>/fonts"
  COMMAND ${CMAKE_COMMAND} -E copy_directory
    "${THIRD_PARTY_DIR}/assets" "$<TARGET_FILE_DIR:sadim>/assets"
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
    "${THIRD_PARTY_DIR}/NOTICES.md"
    "$<TARGET_FILE_DIR:sadim>/NOTICES.md"
  COMMENT "Copying runtime DLLs and bundled UI assets for sadim")

# Self-contained release folder: release/sadim/ with the executable, DLLs, fonts,
# wordmark, README and every licence notice. Build it with
#   cmake --build build --config Release --target sadim_release
add_custom_target(sadim_release
  COMMAND ${CMAKE_COMMAND}
    "-DSADIM_EXE=$<TARGET_FILE:sadim>"
    "-DSADIM_RELEASE_DIR=${CMAKE_CURRENT_SOURCE_DIR}/release/sadim"
    "-DSADIM_THIRD_PARTY=${THIRD_PARTY_DIR}"
    "-DSADIM_README=${CMAKE_CURRENT_SOURCE_DIR}/README.md"
    "-DSADIM_SCREENSHOTS=${CMAKE_CURRENT_SOURCE_DIR}/screenshots"
    -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/stage_release.cmake"
  DEPENDS sadim
  COMMENT "Staging the self-contained release folder in release/sadim")

enable_testing()

add_executable(test_physics tests/test_physics.cpp)
target_link_libraries(test_physics PRIVATE sadim_core)
add_test(NAME physics COMMAND test_physics)

add_executable(test_render tests/test_render.cpp src/render/mesh.cpp src/render/grid.cpp)
target_include_directories(test_render PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/src" ${GLM_INCLUDE_DIR})
add_test(NAME render COMMAND test_render)

# Headless input state-machine test: GLFW constants only, no GLFW/GLEW link.
add_executable(test_input
  tests/test_input.cpp
  src/app/input.cpp
  src/render/grid.cpp)
target_include_directories(test_input PRIVATE ${GLFW_INCLUDE_DIR})
target_link_libraries(test_input PRIVATE sadim_core)
add_test(NAME input COMMAND test_input)

add_executable(test_diagnostics tests/test_diagnostics.cpp)
target_link_libraries(test_diagnostics PRIVATE sadim_core)
add_test(NAME diagnostics COMMAND test_diagnostics)

add_executable(test_elements tests/test_elements.cpp)
target_link_libraries(test_elements PRIVATE sadim_core)
add_test(NAME elements COMMAND test_elements)

add_executable(test_event_queue
  tests/test_event_queue.cpp
  src/app/event_queue.cpp
  src/app/input.cpp
  src/render/grid.cpp)
target_include_directories(test_event_queue PRIVATE ${GLFW_INCLUDE_DIR})
target_link_libraries(test_event_queue PRIVATE sadim_core)
add_test(NAME event_queue COMMAND test_event_queue)

add_executable(test_camera_framing tests/test_camera_framing.cpp)
target_link_libraries(test_camera_framing PRIVATE sadim_core)
add_test(NAME camera_framing COMMAND test_camera_framing)

add_executable(test_experiments tests/test_experiments.cpp)
target_link_libraries(test_experiments PRIVATE sadim_core)
add_test(NAME experiments COMMAND test_experiments)

add_executable(test_replay tests/test_replay.cpp)
target_link_libraries(test_replay PRIVATE sadim_core)
add_test(NAME replay COMMAND test_replay)
