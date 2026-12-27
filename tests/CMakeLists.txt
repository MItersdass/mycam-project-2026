cmake_minimum_required(VERSION 3.21)

# ---------------------------------------------------------------------------
# Standalone core tests: no Qt / OpenCASCADE dependency.
#
#   Modules under test: model/Tool.h, toolpath/ContourToolpath,
#                       gcode/GCodeWriter, gcode/GCodeValidator
#
#   Targets:
#     cam_test         functional self-test (assertions, exit code matters)
#     pocket_test      offset / pocket / island-avoidance tests (exit code matters)
#     offset_stress    diagnostic dump on reflex-vertex contours (always exit 0)
#
# The tests are built against the SAME Clipper2 configuration as the app, so the
# offset behaviour they assert is the one that ships. Toggle with:
#   cmake -S tests -B tests/build -DMYCAM_ENABLE_CLIPPER2=OFF
#
# Usage:
#   cmake -S tests -B tests/build -G "Visual Studio 17 2022" -A x64
#   cmake --build tests/build --config Release
#   .\tests\build\bin\cam_test.exe
#   .\tests\build\bin\pocket_test.exe
# ---------------------------------------------------------------------------
project(MyCAMCoreTests VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(PROJECT_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

# ---------------------------------------------------------------------------
# Clipper2: same vendored copy the application uses
# ---------------------------------------------------------------------------
option(MYCAM_ENABLE_CLIPPER2 "Build tests with the vendored Clipper2 library" ON)

set(CLIPPER2_INCLUDE_DIR "${PROJECT_ROOT}/third_party/clipper2/include")
set(CLIPPER2_SOURCES
    ${PROJECT_ROOT}/third_party/clipper2/src/clipper.engine.cpp
    ${PROJECT_ROOT}/third_party/clipper2/src/clipper.offset.cpp
    ${PROJECT_ROOT}/third_party/clipper2/src/clipper.rectclip.cpp
)

set(CORE_SOURCES
    ${PROJECT_ROOT}/src/toolpath/ContourToolpath.cpp
    ${PROJECT_ROOT}/src/toolpath/ArcFitter.cpp
    ${PROJECT_ROOT}/src/toolpath/LeftoverCheck.cpp
    ${PROJECT_ROOT}/src/toolpath/Drilling.cpp
    ${PROJECT_ROOT}/src/toolpath/CornerClean.cpp
    ${PROJECT_ROOT}/src/toolpath/Playback.cpp
    ${PROJECT_ROOT}/src/gcode/GCodeWriter.cpp
    ${PROJECT_ROOT}/src/gcode/GCodeValidator.cpp
    ${PROJECT_ROOT}/src/toolpath/SurfaceToolpath.cpp
    ${PROJECT_ROOT}/src/geometry/Surface.h
    ${PROJECT_ROOT}/src/geometry/Feature.cpp
    ${PROJECT_ROOT}/src/geometry/Feature.h
    ${PROJECT_ROOT}/src/plan/ProcessPlanner.cpp
    ${PROJECT_ROOT}/src/plan/ProcessPlanner.h
    ${PROJECT_ROOT}/src/gcode/ParamCheck.cpp
    ${PROJECT_ROOT}/src/gcode/GCodeReader.cpp
    ${PROJECT_ROOT}/src/gcode/Runoff.cpp
    ${PROJECT_ROOT}/src/gcode/Program.cpp
    ${PROJECT_ROOT}/src/app/PresetStore.cpp
    ${PROJECT_ROOT}/src/app/OperationItem.cpp
    ${PROJECT_ROOT}/src/app/ToolLibrary.cpp
)

set(CORE_DEFINITIONS "")
set(CORE_INCLUDE_DIRS ${PROJECT_ROOT}/src)

if(MYCAM_ENABLE_CLIPPER2)
    if(NOT EXISTS "${CLIPPER2_INCLUDE_DIR}/clipper2/clipper.h")
        message(FATAL_ERROR
            "MYCAM_ENABLE_CLIPPER2 is ON but third_party/clipper2 is missing.")
    endif()
    list(APPEND CORE_SOURCES ${CLIPPER2_SOURCES})
    list(APPEND CORE_INCLUDE_DIRS ${CLIPPER2_INCLUDE_DIR})
    list(APPEND CORE_DEFINITIONS MYCAM_HAS_CLIPPER2)
    message(STATUS "Tests: Clipper2 ON")
else()
    message(STATUS "Tests: Clipper2 OFF (hand-written miter offset)")
endif()

# Put every executable in one folder regardless of configuration.
function(cam_setup_target target)
    target_include_directories(${target} PRIVATE ${CORE_INCLUDE_DIRS})
    if(CORE_DEFINITIONS)
        target_compile_definitions(${target} PRIVATE ${CORE_DEFINITIONS})
    endif()
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /utf-8 /EHsc)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra)
    endif()
    set_target_properties(${target} PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY_DEBUG          ${CMAKE_BINARY_DIR}/bin
        RUNTIME_OUTPUT_DIRECTORY_RELEASE        ${CMAKE_BINARY_DIR}/bin
        RUNTIME_OUTPUT_DIRECTORY_RELWITHDEBINFO ${CMAKE_BINARY_DIR}/bin
        RUNTIME_OUTPUT_DIRECTORY_MINSIZEREL     ${CMAKE_BINARY_DIR}/bin
    )
endfunction()

# ---------------------------------------------------------------------------
# 1. Functional self-test
# ---------------------------------------------------------------------------
add_executable(cam_test main_test.cpp ${CORE_SOURCES})
cam_setup_target(cam_test)

# ---------------------------------------------------------------------------
# 2. Offset / pocket / island tests
# ---------------------------------------------------------------------------
add_executable(pocket_test pocket_test.cpp ${CORE_SOURCES})
cam_setup_target(pocket_test)

# ---------------------------------------------------------------------------
# 3. Arc recognition and G02/G03 output
# ---------------------------------------------------------------------------
add_executable(arc_test arc_test.cpp ${CORE_SOURCES})
cam_setup_target(arc_test)

# ---------------------------------------------------------------------------
# 4. Parameter presets: text round trip, robustness, file I/O
# ---------------------------------------------------------------------------
add_executable(preset_test preset_test.cpp ${CORE_SOURCES})
cam_setup_target(preset_test)

# ---------------------------------------------------------------------------
# 5. Machine safety: uncut-material detection and parameter validation
# ---------------------------------------------------------------------------
add_executable(safety_test safety_test.cpp ${CORE_SOURCES})
cam_setup_target(safety_test)

# ---------------------------------------------------------------------------
# 6. Drilling cycles: G81 / G83 emission and hole filtering
# ---------------------------------------------------------------------------
add_executable(drill_test drill_test.cpp ${CORE_SOURCES})
cam_setup_target(drill_test)

# ---------------------------------------------------------------------------
# 7. Multi-operation programs: tool changes, per-op settings, abort on failure
# ---------------------------------------------------------------------------
add_executable(program_test program_test.cpp ${CORE_SOURCES})
cam_setup_target(program_test)

# ---------------------------------------------------------------------------
# 8. G-code validator: real hazards caught, fixed cycles not mis-flagged
# ---------------------------------------------------------------------------
add_executable(validator_test validator_test.cpp ${CORE_SOURCES})
cam_setup_target(validator_test)

# ---------------------------------------------------------------------------
# 9. Playback: cursor, interpolation, clamping, traversed prefix
# ---------------------------------------------------------------------------
add_executable(playback_test playback_test.cpp ${CORE_SOURCES})
cam_setup_target(playback_test)

# ---------------------------------------------------------------------------
# 10. Corner cleaning: a small cutter removes what the roughing pass cannot reach
# ---------------------------------------------------------------------------
add_executable(corner_clean_test corner_clean_test.cpp ${CORE_SOURCES})
cam_setup_target(corner_clean_test)

# ---------------------------------------------------------------------------
# 11. Pocket path sanity: no traverse across the part
# ---------------------------------------------------------------------------
add_executable(pocket_path_test pocket_path_test.cpp ${CORE_SOURCES})
cam_setup_target(pocket_path_test)

# ---------------------------------------------------------------------------
# 12. Corner cleaning on the real part shape: 79x47 with four through holes
# ---------------------------------------------------------------------------
add_executable(corner_clean_real corner_clean_real.cpp ${CORE_SOURCES})
cam_setup_target(corner_clean_real)

# ---------------------------------------------------------------------------
# 13. Three-operation program: drill + pocket + corner clean in one file
# ---------------------------------------------------------------------------
add_executable(program_three_test program_three_test.cpp ${CORE_SOURCES})
cam_setup_target(program_three_test)

# ---------------------------------------------------------------------------
# 14. Editable operation list: defaults, conversion, order
# ---------------------------------------------------------------------------
add_executable(operation_list_test operation_list_test.cpp ${CORE_SOURCES})
cam_setup_target(operation_list_test)

# ---------------------------------------------------------------------------
# 15. Tool library: round trip, name sanitising, damaged files
# ---------------------------------------------------------------------------
add_executable(tool_library_test tool_library_test.cpp ${CORE_SOURCES})
cam_setup_target(tool_library_test)

# Informational dump of concentric offsets (always exit 0).
add_executable(offset_debug offset_debug.cpp ${CORE_SOURCES})
cam_setup_target(offset_debug)

add_executable(path_debug path_debug.cpp ${CORE_SOURCES})
cam_setup_target(path_debug)

add_executable(pocket_debug pocket_debug.cpp ${CORE_SOURCES})
cam_setup_target(pocket_debug)

add_executable(leftover_debug leftover_debug.cpp ${CORE_SOURCES})
cam_setup_target(leftover_debug)

add_executable(levels_debug levels_debug.cpp ${CORE_SOURCES})
cam_setup_target(levels_debug)

add_executable(corner_jump_debug corner_jump_debug.cpp ${CORE_SOURCES})
cam_setup_target(corner_jump_debug)

add_executable(gcode_dump gcode_dump.cpp ${CORE_SOURCES})
cam_setup_target(gcode_dump)

# ---------------------------------------------------------------------------
# 16. G-code round trip: read the file back and compare
# ---------------------------------------------------------------------------
add_executable(gcode_roundtrip_test gcode_roundtrip_test.cpp ${CORE_SOURCES})
cam_setup_target(gcode_roundtrip_test)

# ---------------------------------------------------------------------------
# 17. Five-axis (3+2) output
# ---------------------------------------------------------------------------
add_executable(five_axis_test five_axis_test.cpp ${CORE_SOURCES})
cam_setup_target(five_axis_test)

add_executable(five_axis_dump five_axis_dump.cpp ${CORE_SOURCES})
cam_setup_target(five_axis_dump)

# ---------------------------------------------------------------------------
# 18. Surface toolpaths
# ---------------------------------------------------------------------------
add_executable(surface_test surface_test.cpp ${CORE_SOURCES})
cam_setup_target(surface_test)

# ---------------------------------------------------------------------------
# 19. Feature recognition and process planning
# ---------------------------------------------------------------------------
add_executable(process_plan_test process_plan_test.cpp ${CORE_SOURCES})
cam_setup_target(process_plan_test)

add_executable(runoff_debug runoff_debug.cpp ${CORE_SOURCES})
cam_setup_target(runoff_debug)

add_executable(runoff_diff runoff_diff.cpp ${CORE_SOURCES})
cam_setup_target(runoff_diff)

# ---------------------------------------------------------------------------
# 3. Reflex-vertex diagnostic dump (informational, always exit 0)
# ---------------------------------------------------------------------------
add_executable(offset_stress offset_stress.cpp ${CORE_SOURCES})
cam_setup_target(offset_stress)

# ---------------------------------------------------------------------------
# Single command that runs every assertion-based suite
# ---------------------------------------------------------------------------
enable_testing()
add_test(NAME cam_test    COMMAND cam_test)
add_test(NAME pocket_test COMMAND pocket_test)
add_test(NAME arc_test    COMMAND arc_test)
add_test(NAME preset_test COMMAND preset_test)
add_test(NAME safety_test COMMAND safety_test)
add_test(NAME drill_test COMMAND drill_test)
add_test(NAME program_test COMMAND program_test)
add_test(NAME validator_test COMMAND validator_test)
add_test(NAME playback_test COMMAND playback_test)
add_test(NAME corner_clean_test COMMAND corner_clean_test)
add_test(NAME pocket_path_test COMMAND pocket_path_test)
add_test(NAME corner_clean_real COMMAND corner_clean_real)
add_test(NAME program_three_test COMMAND program_three_test)
add_test(NAME operation_list_test COMMAND operation_list_test)
add_test(NAME tool_library_test COMMAND tool_library_test)
add_test(NAME gcode_roundtrip_test COMMAND gcode_roundtrip_test)
add_test(NAME five_axis_test COMMAND five_axis_test)
add_test(NAME surface_test COMMAND surface_test)
add_test(NAME process_plan_test COMMAND process_plan_test)
