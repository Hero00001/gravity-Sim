# Stages a self-contained run folder under release/sadim.
#
# Called from the sadim_release target with the built executable, the release
# folder and the vendored third_party directory. Every file the running app
# needs at start-up (DLLs, fonts, wordmark) and every licence notice it has to
# ship with is copied here, so the folder can be zipped and run on a machine
# with no build tools installed.

if(NOT SADIM_EXE OR NOT SADIM_RELEASE_DIR OR NOT SADIM_THIRD_PARTY)
  message(FATAL_ERROR "stage_release.cmake needs SADIM_EXE, SADIM_RELEASE_DIR and SADIM_THIRD_PARTY")
endif()
if(NOT EXISTS "${SADIM_EXE}")
  message(FATAL_ERROR "Built executable not found: ${SADIM_EXE}")
endif()

# Copies one licence file under a distinct name so no two libraries collide on
# "LICENSE.txt" in the flat licenses folder.
function(stage_licence src dst_name)
  if(NOT EXISTS "${src}")
    message(FATAL_ERROR "Missing licence file: ${src}")
  endif()
  get_filename_component(src_name "${src}" NAME)
  file(COPY "${src}" DESTINATION "${SADIM_RELEASE_DIR}/licenses")
  file(RENAME "${SADIM_RELEASE_DIR}/licenses/${src_name}"
              "${SADIM_RELEASE_DIR}/licenses/${dst_name}")
endfunction()

file(REMOVE_RECURSE "${SADIM_RELEASE_DIR}")
file(MAKE_DIRECTORY "${SADIM_RELEASE_DIR}")
file(MAKE_DIRECTORY "${SADIM_RELEASE_DIR}/fonts")
file(MAKE_DIRECTORY "${SADIM_RELEASE_DIR}/assets")
file(MAKE_DIRECTORY "${SADIM_RELEASE_DIR}/licenses")

# Executable and the two runtime DLLs that sit beside it.
file(COPY "${SADIM_EXE}" DESTINATION "${SADIM_RELEASE_DIR}")
file(COPY "${SADIM_THIRD_PARTY}/glfw/bin/glfw3.dll" DESTINATION "${SADIM_RELEASE_DIR}")
file(COPY "${SADIM_THIRD_PARTY}/glew/bin/glew32.dll" DESTINATION "${SADIM_RELEASE_DIR}")

# Bundled fonts and the pre-rendered wordmark, found relative to the executable.
file(COPY "${SADIM_THIRD_PARTY}/fonts/IBMPlexSans-Regular.ttf"
          "${SADIM_THIRD_PARTY}/fonts/IBMPlexSans-SemiBold.ttf"
          "${SADIM_THIRD_PARTY}/fonts/IBMPlexMono-Regular.ttf"
          "${SADIM_THIRD_PARTY}/fonts/OFL.txt"
     DESTINATION "${SADIM_RELEASE_DIR}/fonts")
file(COPY "${SADIM_THIRD_PARTY}/assets/sadim_wordmark.png"
     DESTINATION "${SADIM_RELEASE_DIR}/assets")

# Aggregated notices and the project readme.
file(COPY "${SADIM_THIRD_PARTY}/NOTICES.md" DESTINATION "${SADIM_RELEASE_DIR}")
if(SADIM_README AND EXISTS "${SADIM_README}")
  file(COPY "${SADIM_README}" DESTINATION "${SADIM_RELEASE_DIR}")
endif()
if(SADIM_SCREENSHOTS AND EXISTS "${SADIM_SCREENSHOTS}")
  file(COPY "${SADIM_SCREENSHOTS}" DESTINATION "${SADIM_RELEASE_DIR}" PATTERN "*.png")
endif()

# Authoritative licence copies for every vendored library.
stage_licence("${SADIM_THIRD_PARTY}/glm/copying.txt" "GLM-copying.txt")
stage_licence("${SADIM_THIRD_PARTY}/glfw/LICENSE.md" "GLFW-LICENSE.md")
stage_licence("${SADIM_THIRD_PARTY}/glew/LICENSE.txt" "GLEW-LICENSE.txt")
stage_licence("${SADIM_THIRD_PARTY}/imgui/LICENSE.txt" "ImGui-LICENSE.txt")
stage_licence("${SADIM_THIRD_PARTY}/implot/LICENSE" "ImPlot-LICENSE")

message(STATUS "Release folder staged at ${SADIM_RELEASE_DIR}")
