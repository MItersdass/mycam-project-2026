cmake_minimum_required(VERSION 3.21)

project(MyCAM VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

# ---------------------------------------------------------------------------
# Qt 6
#
# Qt is installed outside the project (official installer). Point CMake at it
# with CMAKE_PREFIX_PATH. Override on the command line if yours differs:
#   cmake -S . -B build -DCMAKE_PREFIX_PATH="D:/Qt/6.12.0/msvc2022_64"
# ---------------------------------------------------------------------------
if(NOT DEFINED CMAKE_PREFIX_PATH OR CMAKE_PREFIX_PATH STREQUAL "")
    set(CMAKE_PREFIX_PATH "D:/Qt/6.12.0/msvc2022_64" CACHE PATH "Qt6 installation prefix")
endif()

find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets)
qt_standard_project_setup()

message(STATUS "Qt6 version: ${Qt6_VERSION}")

# ---------------------------------------------------------------------------
# Optional: OpenCASCADE (needed for STEP import and 3D display)
#
# Disabled by default so the project configures and builds without OCCT.
# Enable once OCCT is installed:
#   cmake -S . -B build -DMYCAM_ENABLE_OCCT=ON
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
# Optional: OpenCASCADE (needed for STEP import and 3D display)
#
# Disabled by default so the project configures without OCCT.
# A prebuilt OCCT is available in the FreeCAD LibPack; point MYCAM_OCCT_ROOT at
# the extracted LibPack folder and enable the option:
#
#   cmake -S . -B build -DMYCAM_ENABLE_OCCT=ON ^
#         -DMYCAM_OCCT_ROOT="D:/MyCAM-deps/LibPack/LibPack-26.3.0-v3.5.6-x64-Release"
# ---------------------------------------------------------------------------
option(MYCAM_ENABLE_OCCT "Build with OpenCASCADE (STEP import / 3D view)" OFF)

set(MYCAM_OCCT_ROOT "" CACHE PATH "Root of a prebuilt OpenCASCADE / FreeCAD LibPack")

# NOTE: OCCT 8.x renamed the STEP modules. TKSTEP / TKSTEPBase / TKSTEPAttr /
# TKXDESTEP were merged into TKDESTEP. Older builds only have the TKSTEP names,
# so we accept whichever set the installed package provides.
set(OCCT_MODULES
    TKernel TKMath TKG2d TKG3d TKGeomBase TKBRep TKGeomAlgo TKTopAlgo
    TKPrim TKBO TKBool TKXSBase TKService TKV3d TKOpenGl
)
set(OCCT_STEP_MODULES_NEW TKDESTEP)
set(OCCT_STEP_MODULES_OLD TKSTEP TKSTEPBase TKSTEPAttr TKXDESTEP)

if(MYCAM_ENABLE_OCCT)
    if(MYCAM_OCCT_ROOT AND EXISTS "${MYCAM_OCCT_ROOT}/cmake")
        list(PREPEND CMAKE_PREFIX_PATH "${MYCAM_OCCT_ROOT}/cmake")
    endif()

    find_package(OpenCASCADE REQUIRED)
    message(STATUS "OpenCASCADE version: ${OpenCASCADE_VERSION}")
    message(STATUS "OpenCASCADE include: ${OpenCASCADE_INCLUDE_DIR}")
    message(STATUS "OpenCASCADE library: ${OpenCASCADE_LIBRARY_DIR}")

    # The FreeCAD LibPack exports bare module names (TKernel, TKMath, ...),
    # while upstream OCCT exports namespaced targets (OpenCASCADE::TKernel).
    # Resolve each module against whichever naming the package uses.
    set(OCCT_TARGETS)
    set(_occt_missing)

    foreach(_lib ${OCCT_MODULES})
        if(TARGET OpenCASCADE::${_lib})
            list(APPEND OCCT_TARGETS OpenCASCADE::${_lib})
        elseif(TARGET ${_lib})
            list(APPEND OCCT_TARGETS ${_lib})
        else()
            list(APPEND _occt_missing ${_lib})
        endif()
    endforeach()

    # STEP module: new name first, then the legacy set.
    set(_step_found FALSE)
    foreach(_lib ${OCCT_STEP_MODULES_NEW})
        if(TARGET OpenCASCADE::${_lib})
            list(APPEND OCCT_TARGETS OpenCASCADE::${_lib})
            set(_step_found TRUE)
            break()
        elseif(TARGET ${_lib})
            list(APPEND OCCT_TARGETS ${_lib})
            set(_step_found TRUE)
            break()
        endif()
    endforeach()
    if(NOT _step_found)
        foreach(_lib ${OCCT_STEP_MODULES_OLD})
            if(TARGET OpenCASCADE::${_lib})
                list(APPEND OCCT_TARGETS OpenCASCADE::${_lib})
                set(_step_found TRUE)
            elseif(TARGET ${_lib})
                list(APPEND OCCT_TARGETS ${_lib})
                set(_step_found TRUE)
            endif()
        endforeach()
    endif()
    if(NOT _step_found)
        list(APPEND _occt_missing "STEP module (TKDESTEP or TKSTEP)")
    endif()

    if(_occt_missing)
        message(FATAL_ERROR
            "OpenCASCADE is missing required modules: ${_occt_missing}\n"
            "Check MYCAM_OCCT_ROOT (currently '${MYCAM_OCCT_ROOT}').")
    endif()

    message(STATUS "OCCT link targets: ${OCCT_TARGETS}")
else()
    message(STATUS "OpenCASCADE disabled (MYCAM_ENABLE_OCCT=OFF)")
    set(OCCT_TARGETS)
endif()

# ---------------------------------------------------------------------------
# Clipper2 (robust polygon offsetting and boolean operations)
#
# Vendored under third_party/clipper2 so the project builds with no package
# manager and no network access. Clipper2 needs no external dependencies.
#
# Enable with -DMYCAM_ENABLE_CLIPPER2=ON. Without it the hand-written miter
# offset is used, which is only exact for convex contours.
# ---------------------------------------------------------------------------
option(MYCAM_ENABLE_CLIPPER2 "Build with the vendored Clipper2 library" ON)

set(CLIPPER2_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/clipper2/include")
set(CLIPPER2_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/clipper2/src/clipper.engine.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/clipper2/src/clipper.offset.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/clipper2/src/clipper.rectclip.cpp
)

if(MYCAM_ENABLE_CLIPPER2)
    if(EXISTS "${CLIPPER2_INCLUDE_DIR}/clipper2/clipper.h")
        message(STATUS "Clipper2: vendored at ${CLIPPER2_INCLUDE_DIR}")
    else()
        message(FATAL_ERROR
            "MYCAM_ENABLE_CLIPPER2 is ON but third_party/clipper2 is missing.\n"
            "Expected: ${CLIPPER2_INCLUDE_DIR}/clipper2/clipper.h")
    endif()
else()
    message(STATUS "Clipper2 disabled (MYCAM_ENABLE_CLIPPER2=OFF)")
    set(CLIPPER2_SOURCES)
endif()

# ---------------------------------------------------------------------------
# Sources
#
# Modules that require Qt / OCCT are only compiled when the dependency is on,
# so the project stays buildable at every step of the port.
# ---------------------------------------------------------------------------
set(APP_SOURCES
    src/main.cpp
    src/app/MainWindow.cpp
    src/app/MainWindow.h
    src/app/GCodeHighlighter.cpp
    src/app/GCodeHighlighter.h
)

# Dependency-free core (always built).
list(APPEND APP_SOURCES
    src/model/Tool.h
    src/toolpath/ContourToolpath.cpp
    src/toolpath/ContourToolpath.h
    src/toolpath/ArcFitter.cpp
    src/toolpath/ArcFitter.h
    src/toolpath/LeftoverCheck.cpp
    src/toolpath/LeftoverCheck.h
    src/toolpath/Drilling.cpp
    src/toolpath/Drilling.h
    src/toolpath/CornerClean.cpp
    src/toolpath/CornerClean.h
    src/toolpath/Playback.cpp
    src/toolpath/Playback.h
    src/toolpath/SurfaceToolpath.cpp
    src/toolpath/SurfaceToolpath.h
    src/gcode/GCodeWriter.cpp
    src/gcode/GCodeWriter.h
    src/gcode/GCodeReader.cpp
    src/gcode/GCodeReader.h
    src/gcode/Runoff.cpp
    src/gcode/Runoff.h
    src/gcode/GCodeValidator.cpp
    src/gcode/GCodeValidator.h
    src/gcode/ParamCheck.cpp
    src/gcode/ParamCheck.h
    src/gcode/Program.cpp
    src/gcode/Program.h
    src/app/OperationItem.cpp
    src/app/OperationItem.h
    src/app/PresetStore.cpp
    src/app/ToolLibrary.cpp
    src/app/ToolLibrary.h
    src/app/PresetStore.h
)

# 2D contour preview. Despite the file name, this implementation uses Qt only
# (it will be replaced by the real OCCT 3D view once OpenCASCADE is enabled).
list(APPEND APP_SOURCES
    src/render/OcctView.cpp
    src/render/OcctView.h
)

# STEP import and contour extraction genuinely require OpenCASCADE.
if(MYCAM_ENABLE_OCCT)
    list(APPEND APP_SOURCES
        src/geometry/StepImporter.cpp
        src/geometry/StepImporter.h
        src/geometry/ContourExtractor.cpp
        src/geometry/ContourExtractor.h
    src/geometry/StepSurfaces.cpp
    src/geometry/StepSurfaces.h
    src/geometry/Surface.h
    src/geometry/Feature.cpp
    src/geometry/Feature.h
    src/geometry/FeatureRecognizer.cpp
    src/geometry/FeatureRecognizer.h
    src/plan/ProcessPlanner.cpp
    src/plan/ProcessPlanner.h
        src/render/OcctViewer.cpp
        src/render/OcctViewer.h
    )
endif()

if(MYCAM_ENABLE_CLIPPER2)
    list(APPEND APP_SOURCES ${CLIPPER2_SOURCES})
endif()

add_executable(MyCAM ${APP_SOURCES})

target_include_directories(MyCAM PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

if(MYCAM_ENABLE_CLIPPER2)
    target_include_directories(MyCAM PRIVATE ${CLIPPER2_INCLUDE_DIR})
endif()

target_link_libraries(MyCAM PRIVATE
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
    Qt6::OpenGL
    Qt6::OpenGLWidgets
)

if(MYCAM_ENABLE_OCCT AND OCCT_TARGETS)
    target_link_libraries(MyCAM PRIVATE ${OCCT_TARGETS})
endif()

if(MYCAM_ENABLE_CLIPPER2)
    target_compile_definitions(MyCAM PRIVATE MYCAM_HAS_CLIPPER2)
endif()

if(MYCAM_ENABLE_OCCT)
    target_compile_definitions(MyCAM PRIVATE MYCAM_HAS_OCCT)

    # OCCT headers live in a flat include directory (LibPack layout).
    if(OpenCASCADE_INCLUDE_DIR)
        target_include_directories(MyCAM PRIVATE ${OpenCASCADE_INCLUDE_DIR})
    endif()
endif()

if(MSVC)
    target_compile_options(MyCAM PRIVATE /W4 /utf-8 /EHsc)
endif()

# GUI subsystem on Windows: no console window.
set_target_properties(MyCAM PROPERTIES WIN32_EXECUTABLE TRUE)

# Keep every configuration in one folder so the exe path is predictable.
set_target_properties(MyCAM PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY_DEBUG          ${CMAKE_BINARY_DIR}/bin
    RUNTIME_OUTPUT_DIRECTORY_RELEASE        ${CMAKE_BINARY_DIR}/bin
    RUNTIME_OUTPUT_DIRECTORY_RELWITHDEBINFO ${CMAKE_BINARY_DIR}/bin
    RUNTIME_OUTPUT_DIRECTORY_MINSIZEREL     ${CMAKE_BINARY_DIR}/bin
)

# ---------------------------------------------------------------------------
# Deploy Qt runtime next to the exe (Windows only).
# Runs windeployqt after each build so the exe can be launched directly.
# ---------------------------------------------------------------------------
if(WIN32)
    get_target_property(QT_QMAKE Qt6::qmake IMPORTED_LOCATION)
    get_filename_component(QT_BIN_DIR "${QT_QMAKE}" DIRECTORY)

    add_custom_command(TARGET MyCAM POST_BUILD
        COMMAND "${QT_BIN_DIR}/windeployqt.exe"
                --no-translations
                --no-system-d3d-compiler
                --no-opengl-sw
                "$<TARGET_FILE:MyCAM>"
        COMMENT "Deploying Qt runtime next to MyCAM.exe"
    )
endif()

# ---------------------------------------------------------------------------
# Deploy the OpenCASCADE runtime next to the exe.
#
# OCCT DLLs are not found through PATH when the exe is launched from Explorer,
# so copy them beside MyCAM.exe after every build.
# ---------------------------------------------------------------------------
if(WIN32 AND MYCAM_ENABLE_OCCT)
    # Derive the OCCT runtime directory. Prefer the explicitly provided LibPack
    # root; fall back to walking up from the library/include directory that
    # find_package reported (some OCCT builds do not export *_LIBRARY_DIR).
    set(OCCT_BIN_DIR "")

    if(MYCAM_OCCT_ROOT AND EXISTS "${MYCAM_OCCT_ROOT}/bin")
        set(OCCT_BIN_DIR "${MYCAM_OCCT_ROOT}/bin")
    elseif(OpenCASCADE_LIBRARY_DIR)
        get_filename_component(_occt_lib "${OpenCASCADE_LIBRARY_DIR}" ABSOLUTE)
        get_filename_component(_occt_root "${_occt_lib}" DIRECTORY)
        if(EXISTS "${_occt_root}/bin")
            set(OCCT_BIN_DIR "${_occt_root}/bin")
        endif()
    elseif(OpenCASCADE_INCLUDE_DIR)
        get_filename_component(_occt_inc "${OpenCASCADE_INCLUDE_DIR}" ABSOLUTE)
        get_filename_component(_occt_root "${_occt_inc}" DIRECTORY)
        if(EXISTS "${_occt_root}/bin")
            set(OCCT_BIN_DIR "${_occt_root}/bin")
        endif()
    endif()

    if(OCCT_BIN_DIR)
        # The FreeCAD LibPack bin folder also contains Boost, Qt tools and the
        # whole FreeCAD runtime (500+ files). We only need the OCCT toolkits,
        # which are named TK<Capital>*.dll (tk86 / tk86t are the Tcl stubs).
        #
        # NOTE: CMake's file(GLOB) has no character-class support, so glob
        # everything and filter the filenames here.
        file(GLOB _occt_all_dlls "${OCCT_BIN_DIR}/*.dll")

        set(_occt_dlls)
        foreach(_f ${_occt_all_dlls})
            get_filename_component(_name "${_f}" NAME)
            # OCCT toolkits all start with "TK". The only look-alikes in the
            # LibPack are the Tcl/Tk stubs (tk86.dll, tk86t.dll), which are
            # lowercase and must not be copied.
            if(_name MATCHES "^TK.*\\.dll$")
                list(APPEND _occt_dlls "${_f}")
            endif()
        endforeach()

        # Third-party runtime libraries required by the OCCT toolkits we link.
        # TKService needs FreeType for font rendering, and FreeType in turn
        # needs zlib and libpng.
        foreach(_dep freetype.dll z.dll libpng16.dll)
            if(EXISTS "${OCCT_BIN_DIR}/${_dep}")
                list(APPEND _occt_dlls "${OCCT_BIN_DIR}/${_dep}")
            else()
                message(WARNING "OCCT runtime dependency not found: ${_dep}")
            endif()
        endforeach()

        list(LENGTH _occt_dlls _occt_dll_count)
        message(STATUS "Deploying ${_occt_dll_count} OpenCASCADE DLLs from ${OCCT_BIN_DIR}")

        foreach(_dll ${_occt_dlls})
            add_custom_command(TARGET MyCAM POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                        "${_dll}"
                        "$<TARGET_FILE_DIR:MyCAM>"
            )
        endforeach()
    else()
        message(WARNING "Could not locate the OCCT runtime directory (bin).")
    endif()
endif()

# ---------------------------------------------------------------------------
# Summary
# ---------------------------------------------------------------------------
message(STATUS "----------------------------------------------------------")
message(STATUS "MyCAM build configuration")
message(STATUS "  Qt6              : ${Qt6_VERSION}")
message(STATUS "  OpenCASCADE      : ${MYCAM_ENABLE_OCCT}")
if(MYCAM_ENABLE_OCCT)
    message(STATUS "  OCCT version     : ${OpenCASCADE_VERSION}")
    message(STATUS "  OCCT root        : ${MYCAM_OCCT_ROOT}")
endif()
message(STATUS "  Clipper2         : ${MYCAM_ENABLE_CLIPPER2}")
message(STATUS "  Output directory : ${CMAKE_BINARY_DIR}/bin")
message(STATUS "----------------------------------------------------------")