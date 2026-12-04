cmake_minimum_required(VERSION 3.20)
project(MotionStudio VERSION 0.5.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets Concurrent Network Xml)

# MSVC: our own targets only (open62541 brings its own flags). Sources hold
# UTF-8 literals (›, ×, °), use M_PI, and the test file is large.
function(motionstudio_target_options target)
    if(MSVC)
        target_compile_options(${target} PRIVATE /utf-8 /permissive- /Zc:__cplusplus /bigobj)
        target_compile_definitions(${target} PRIVATE
            _USE_MATH_DEFINES NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)
    endif()
endfunction()

# Windows has no rpath: copy the MuJoCo DLL next to each program
function(motionstudio_runtime_dlls target)
    if(WIN32 AND TARGET mujoco)
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different $<TARGET_FILE:mujoco> $<TARGET_FILE_DIR:${target}>
            VERBATIM)
    endif()
endfunction()

# nlohmann/json via FetchContent
include(FetchContent)
FetchContent_Declare(
    nlohmann_json
    GIT_REPOSITORY https://github.com/nlohmann/json.git
    GIT_TAG        v3.11.3
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(nlohmann_json)

# MuJoCo — point to the extracted pre-built archive
# Default: ~/mujoco-3.10.0 (Windows: %USERPROFILE%\mujoco-3.10.0, else
# D:\mujoco-3.10.0). Override with -DMUJOCO_ROOT=<path> or the MUJOCO_ROOT
# environment variable.
if(DEFINED ENV{MUJOCO_ROOT})
    set(_mujoco_default "$ENV{MUJOCO_ROOT}")
elseif(WIN32)
    file(TO_CMAKE_PATH "$ENV{USERPROFILE}/mujoco-3.10.0" _mujoco_default)
    if(NOT EXISTS "${_mujoco_default}/include/mujoco/mujoco.h" AND EXISTS "D:/mujoco-3.10.0/include/mujoco/mujoco.h")
        set(_mujoco_default "D:/mujoco-3.10.0")
    endif()
else()
    set(_mujoco_default "$ENV{HOME}/mujoco-3.10.0")
endif()
set(MUJOCO_ROOT "${_mujoco_default}" CACHE PATH "Path to extracted MuJoCo directory")

if(EXISTS "${MUJOCO_ROOT}/include/mujoco/mujoco.h")
    message(STATUS "MuJoCo found at ${MUJOCO_ROOT}")
    add_library(mujoco SHARED IMPORTED)
    if(WIN32)
        set_target_properties(mujoco PROPERTIES
            IMPORTED_LOCATION "${MUJOCO_ROOT}/bin/mujoco.dll"
            IMPORTED_IMPLIB "${MUJOCO_ROOT}/lib/mujoco.lib"
            INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_ROOT}/include"
        )
    else()
        set_target_properties(mujoco PROPERTIES
            IMPORTED_LOCATION "${MUJOCO_ROOT}/lib/libmujoco.so.3.10.0"
            INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_ROOT}/include"
        )
    endif()
    set(MUJOCO_FOUND TRUE)
else()
    message(WARNING "MuJoCo not found at ${MUJOCO_ROOT}. Simulation will use stub backend.")
    set(MUJOCO_FOUND FALSE)
endif()

# OpenCASCADE (OCCT) — STEP import. Optional, same pattern as MuJoCo:
# without it, STEP import is compiled out (no OCCT_ENABLED define).
# cmake/FindOcct.cmake says where it looks (Windows folder, CMake package,
# system packages); -DMOTIONSTUDIO_STEP=OFF builds without it.
option(MOTIONSTUDIO_STEP "STEP import with OpenCASCADE, when found" ON)
# Windows: STEP import is a plugin (MotionStudioStep.dll) that the app loads
# at run time, so it starts without OCCT and OCCT can be installed later.
# Off: OCCT is linked into the core, as on Linux.
if(WIN32)
    set(_step_plugin_default ON)
else()
    set(_step_plugin_default OFF)
endif()
option(MOTIONSTUDIO_STEP_PLUGIN "Load STEP import (OpenCASCADE) at run time from a plugin" ${_step_plugin_default})
if(MOTIONSTUDIO_STEP_PLUGIN AND NOT WIN32)
    message(FATAL_ERROR "MOTIONSTUDIO_STEP_PLUGIN is Windows-only; Linux links OpenCASCADE into the core")
endif()
# Dev builds: the plugin finds OCCT where CMake found it (MS_NO_DEV_OCCT=1
# at run time skips it). Turn off for builds that are shipped.
option(MOTIONSTUDIO_DEV_OCCT "Let the STEP plugin use the OpenCASCADE CMake found" ON)
set(OCCT_FOUND FALSE)
if(MOTIONSTUDIO_STEP)
    include(cmake/FindOcct.cmake)
endif()
if(OCCT_FOUND)
    message(STATUS "OpenCASCADE ${OCCT_VERSION} found (${OCCT_LIBRARY_DIR}) — STEP import enabled")
elseif(NOT MOTIONSTUDIO_STEP)
    message(STATUS "STEP import is off (MOTIONSTUDIO_STEP=OFF)")
elseif(WIN32)
    message(WARNING "OpenCASCADE not found: STEP import is off. Set MS_OCCT_DIR to an OCCT 7.9.3 "
                    "folder (README: Building on Windows → OpenCASCADE).")
else()
    message(WARNING "OpenCASCADE not found. STEP import will be disabled. "
                    "Install libocct-data-exchange-dev, libocct-ocaf-dev, "
                    "libocct-modeling-algorithms-dev to enable it.")
endif()

# open62541 — the OPC UA server (Tools › OPC UA). Optional, on by default:
# fetched and built as a static library with only what the server needs
# (no encryption, so no system dependencies). Off: OPC UA compiles out.
option(MOTIONSTUDIO_OPCUA "Build the OPC UA server (fetches open62541)" ON)
if(MOTIONSTUDIO_OPCUA)
    set(UA_ENABLE_ENCRYPTION OFF CACHE STRING "" FORCE)
    set(UA_ENABLE_PUBSUB OFF CACHE BOOL "" FORCE)
    set(UA_ENABLE_PUBSUB_INFORMATIONMODEL OFF CACHE BOOL "" FORCE)
    set(UA_ENABLE_HISTORIZING OFF CACHE BOOL "" FORCE)
    set(UA_ENABLE_DA OFF CACHE BOOL "" FORCE)
    set(UA_ENABLE_DIAGNOSTICS OFF CACHE BOOL "" FORCE)
    set(UA_ENABLE_JSON_ENCODING OFF CACHE BOOL "" FORCE)
    set(UA_ENABLE_MQTT OFF CACHE BOOL "" FORCE)
    set(UA_NAMESPACE_ZERO REDUCED CACHE STRING "" FORCE)
    set(UA_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(UA_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
    set(UA_MULTITHREADING 0 CACHE STRING "" FORCE)
    set(UA_LOGLEVEL 300 CACHE STRING "" FORCE)
    FetchContent_Declare(
        open62541
        GIT_REPOSITORY https://github.com/open62541/open62541.git
        GIT_TAG        v1.4.16
        GIT_SHALLOW    TRUE
        EXCLUDE_FROM_ALL
    )
    FetchContent_MakeAvailable(open62541)
    if(MSVC)
        set_source_files_properties("${open62541_SOURCE_DIR}/src/ua_util.c"
            DIRECTORY "${open62541_SOURCE_DIR}" "${open62541_BINARY_DIR}"
            PROPERTIES COMPILE_OPTIONS "/FI${CMAKE_CURRENT_SOURCE_DIR}/cmake/open62541-win32-prelude.h")
    endif()
    message(STATUS "OPC UA server enabled (open62541 v1.4.16)")
endif()

# Windows: the in-app installer for optional components (OpenCASCADE for STEP
# import) unpacks zips with miniz, fetched like open62541
if(WIN32)
    # Only its sources: its own CMakeLists asks for a CMake older than 3.5
    FetchContent_Declare(
        miniz
        GIT_REPOSITORY https://github.com/richgel999/miniz.git
        GIT_TAG        3.0.2
        GIT_SHALLOW    TRUE
        SOURCE_SUBDIR  no-cmake
    )
    FetchContent_MakeAvailable(miniz)
    file(WRITE "${CMAKE_BINARY_DIR}/generated/miniz/miniz_export.h" "#pragma once\n#define MINIZ_EXPORT\n")
    add_library(miniz STATIC
        "${miniz_SOURCE_DIR}/miniz.c" "${miniz_SOURCE_DIR}/miniz_tdef.c"
        "${miniz_SOURCE_DIR}/miniz_tinfl.c" "${miniz_SOURCE_DIR}/miniz_zip.c")
    target_include_directories(miniz PUBLIC "${miniz_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/generated/miniz")
    target_compile_definitions(miniz PUBLIC MINIZ_NO_ZLIB_COMPATIBLE_NAMES _CRT_SECURE_NO_WARNINGS)
endif()

# Everything that does not need widgets or OpenGL: scene, automation,
# physics, file I/O. The app and the (optional) tests link it.
add_library(MotionStudioCore STATIC
    core.qrc
    src/core/Catalog.cpp
    src/scene/SceneGraph.cpp
    src/scene/UndoManager.cpp
    src/scene/MeshWeld.cpp
    src/scene/PrimitiveMesh.cpp
    src/scene/SceneQuery.cpp
    src/scene/Interference.cpp
    src/scene/SceneMerge.cpp
    src/scene/Assembly.cpp
    src/physics/SimulationEngine.cpp
    src/physics/Recording.cpp
    src/automation/Expression.cpp
    src/automation/AutomationEngine.cpp
    src/automation/Sensors.cpp
    src/automation/Kinematics.cpp
    src/automation/Learn.cpp
    src/automation/Take.cpp
    src/serialization/ProjectSerializer.cpp
    src/import/StepImporter.cpp
    src/import/StepBackend.cpp
    src/io/ModbusServer.cpp
    src/io/Ffmpeg.cpp
    src/io/TcpListen.cpp
    src/io/OpcUaServer.cpp
    src/io/OpcUaClient.cpp
    src/io/ApiServer.cpp
    src/io/RobotFormats.cpp
    src/io/ApiScene.cpp
    src/io/ApiAutomation.cpp
    src/io/ApiEdit.cpp
    src/io/ApiRobots.cpp
    src/io/ApiIo.cpp
    src/viewport/MeshFeatures.cpp
    src/robot/RobotBuilder.cpp
    src/robot/RobotAnalysis.cpp
    src/robot/HumanoidBuilder.cpp
    src/robot/Gait.cpp
)
target_include_directories(MotionStudioCore PUBLIC src)
# The pinned OpenCASCADE downloads for the in-app installer (OcctRuntime.h)
include(cmake/OcctRuntime.cmake)
# The pinned ffmpeg download for video export (FfmpegRuntime.h)
include(cmake/FfmpegRuntime.cmake)
target_include_directories(MotionStudioCore PUBLIC "${CMAKE_BINARY_DIR}/generated")
motionstudio_target_options(MotionStudioCore)
target_link_libraries(MotionStudioCore PUBLIC Qt6::Core Qt6::Gui Qt6::Network Qt6::Xml Qt6::Concurrent)
if(WIN32)
    target_link_libraries(MotionStudioCore PUBLIC ws2_32 iphlpapi)   # TcpListen.cpp: exclusive sockets, listener table
    # In-app installer for optional components (OpenCASCADE, ffmpeg)
    target_sources(MotionStudioCore PRIVATE src/io/ComponentManager.cpp src/import/OcctComponent.cpp)
    target_link_libraries(MotionStudioCore PRIVATE miniz)
    target_compile_definitions(MotionStudioCore PUBLIC MS_COMPONENTS)
endif()

if(MUJOCO_FOUND)
    target_link_libraries(MotionStudioCore PUBLIC mujoco)
    target_compile_definitions(MotionStudioCore PUBLIC MUJOCO_ENABLED)
endif()

if(MOTIONSTUDIO_OPCUA)
    target_link_libraries(MotionStudioCore PRIVATE open62541::open62541)
    target_compile_definitions(MotionStudioCore PUBLIC OPCUA_ENABLED)
endif()

if(OCCT_FOUND AND MOTIONSTUDIO_STEP_PLUGIN)
    # MotionStudioStep.dll: the OCCT code, OCCT and Qt; the core doesn't link OCCT
    add_library(MotionStudioStep SHARED src/import/occt/StepOcct.cpp src/import/occt/StepPlugin.cpp)
    target_include_directories(MotionStudioStep PRIVATE src)
    motionstudio_target_options(MotionStudioStep)
    target_link_libraries(MotionStudioStep PRIVATE Qt6::Core Qt6::Gui occt::step)
    target_compile_definitions(MotionStudioCore PRIVATE MS_STEP_PLUGIN MS_OCCT_VERSION="${OCCT_VERSION}")
    target_link_libraries(MotionStudioCore PUBLIC version)   # StepBackend reads TKernel.dll's version
    if(MOTIONSTUDIO_DEV_OCCT)
        string(REPLACE ";" "|" _occt_bins "${OCCT_BIN_DIRS}")
        target_compile_definitions(MotionStudioCore PRIVATE MS_DEV_OCCT_BIN="${_occt_bins}")
    endif()
    # Built with anything that links the core, into the same folder
    add_dependencies(MotionStudioCore MotionStudioStep)
elseif(OCCT_FOUND)
    target_sources(MotionStudioCore PRIVATE src/import/occt/StepOcct.cpp)
    target_link_libraries(MotionStudioCore PUBLIC occt::step)
    target_compile_definitions(MotionStudioCore PRIVATE MS_STEP_BUILTIN)
endif()

set(SOURCES
    src/main.cpp
    src/MainWindow.cpp
    src/MainWindowApi.cpp
    src/viewport/Camera.cpp
    src/viewport/Viewport.cpp
    src/viewport/LightingPanel.cpp
    src/viewport/SectionPanel.cpp
    src/viewport/AssemblePanel.cpp
    src/viewport/ViewCube.cpp
    src/ui/HierarchyPanel.cpp
    src/ui/PropertiesPanel.cpp
    src/ui/TemplateDialog.cpp
    src/ui/HelpDialog.cpp
    src/ui/ImportProgressDialog.cpp
    src/ui/Theme.cpp
    src/ui/Island.cpp
    src/ui/TimelineBar.cpp
    src/ui/VideoExport.cpp
    src/ui/ValueRecorder.cpp
    src/ui/ModbusDialog.cpp
    src/ui/OpcUaDialog.cpp
    src/ui/StepSupportDialog.cpp
    src/ui/OpcUaClientPanel.cpp
    src/ui/ApiServerDialog.cpp
    src/ui/robot/RobotSketch.cpp
    src/ui/robot/RobotAnalysisPanel.cpp
    src/ui/robot/RobotBuilderDialog.cpp
    src/ui/robot/RobotAnalyzerDialog.cpp
    src/ui/robot/HumanoidBuilderDialog.cpp
    src/ui/automation/AutomationCommon.cpp
    src/ui/automation/AutomationPanel.cpp
    src/ui/automation/ExpressionEdit.cpp
    src/ui/automation/SignalsPage.cpp
    src/ui/automation/SensorDialog.cpp
    src/ui/automation/PartFlowPage.cpp
    src/ui/automation/ActuatorsPage.cpp
    src/ui/automation/SequencesPage.cpp
    src/ui/automation/MotionsPage.cpp
    src/ui/automation/TrainDialog.cpp
    src/ui/automation/RuntimePage.cpp
    src/ui/automation/GanttView.cpp
    src/ui/automation/SignalTracePlot.cpp
    resources.qrc
)

if(WIN32)
    # Icon and version info; a GUI program, so no console window opens with it
    set(MS_RC_ICON "${CMAKE_CURRENT_SOURCE_DIR}/resources/windows/MotionStudio.ico")
    configure_file(resources/windows/MotionStudio.rc.in "${CMAKE_CURRENT_BINARY_DIR}/MotionStudio.rc" @ONLY)
    list(APPEND SOURCES "${CMAKE_CURRENT_BINARY_DIR}/MotionStudio.rc")
endif()

add_executable(MotionStudio ${SOURCES})
set_target_properties(MotionStudio PROPERTIES WIN32_EXECUTABLE ON)
target_compile_definitions(MotionStudio PRIVATE MS_VERSION="${PROJECT_VERSION}")   # project(VERSION) is the one place
motionstudio_target_options(MotionStudio)
motionstudio_runtime_dlls(MotionStudio)

target_link_libraries(MotionStudio
    PRIVATE
    MotionStudioCore
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
    Qt6::OpenGL
    Qt6::OpenGLWidgets
    Qt6::Concurrent
    Qt6::Network
    nlohmann_json::nlohmann_json
)

# The robot API without the app window: motionstudio-server project.mstudio
add_executable(motionstudio-server src/server/main.cpp)
target_link_libraries(motionstudio-server PRIVATE MotionStudioCore)
motionstudio_target_options(motionstudio-server)
motionstudio_runtime_dlls(motionstudio-server)
target_compile_definitions(motionstudio-server PRIVATE MS_VERSION="${PROJECT_VERSION}")

# Windows program folder: cmake --install build --component MotionStudio --prefix windows/stage
# (the component keeps the fetched libraries' own install rules out). The
# packaging step adds Qt (windeployqt) and the MSVC runtime, then the installer.
if(WIN32)
    install(TARGETS MotionStudio motionstudio-server RUNTIME DESTINATION . COMPONENT MotionStudio)
    if(TARGET MotionStudioStep)
        install(TARGETS MotionStudioStep RUNTIME DESTINATION . COMPONENT MotionStudio)
    endif()
    if(TARGET mujoco)
        install(FILES $<TARGET_FILE:mujoco> DESTINATION . COMPONENT MotionStudio)
    endif()
    install(FILES LICENSE DESTINATION . RENAME LICENSE.txt COMPONENT MotionStudio)
    install(DIRECTORY windows/licenses/ DESTINATION licenses COMPONENT MotionStudio)
    install(FILES resources/fonts/OFL-PlusJakartaSans.txt resources/icons/LICENSE-lucide.txt
            DESTINATION licenses COMPONENT MotionStudio)
    install(FILES "${miniz_SOURCE_DIR}/LICENSE" DESTINATION licenses RENAME miniz-LICENSE.txt COMPONENT MotionStudio)
    install(FILES "${nlohmann_json_SOURCE_DIR}/LICENSE.MIT" DESTINATION licenses
            RENAME nlohmann_json-LICENSE.txt COMPONENT MotionStudio)
endif()

# Headless regression tests for the core: cmake -DMOTIONSTUDIO_TESTS=ON,
# then ./build/MotionStudioTests (exit code 0 = all passed)
option(MOTIONSTUDIO_TESTS "Build the core regression tests" OFF)
if(MOTIONSTUDIO_TESTS)
    add_executable(MotionStudioTests tests/main.cpp)
    target_link_libraries(MotionStudioTests PRIVATE MotionStudioCore)
    if(WIN32)
        target_link_libraries(MotionStudioTests PRIVATE miniz)   # writes the components tests' zips
    endif()
    motionstudio_target_options(MotionStudioTests)
    motionstudio_runtime_dlls(MotionStudioTests)
    target_compile_definitions(MotionStudioTests PRIVATE MS_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
    if(MOTIONSTUDIO_OPCUA)
        # The OPC UA test talks to the server with open62541's own client
        target_link_libraries(MotionStudioTests PRIVATE open62541::open62541)
    endif()
    if(OCCT_FOUND)
        # The STEP import tests write their own small assemblies with OCCT
        target_link_libraries(MotionStudioTests PRIVATE occt::step TKPrim)
        target_compile_definitions(MotionStudioTests PRIVATE OCCT_ENABLED)
        if(MOTIONSTUDIO_STEP_PLUGIN)
            list(GET OCCT_BIN_DIRS 0 _occt_bin0)
            target_compile_definitions(MotionStudioTests PRIVATE MS_STEP_PLUGIN MS_TEST_OCCT_BIN="${_occt_bin0}")
        endif()
    endif()
endif()

# MotionStudio for AI agents: the MCP server (mcp/)
option(MOTIONSTUDIO_MCP "Build motionstudio-mcp, the Model Context Protocol server for AI agents" ON)
if(MOTIONSTUDIO_MCP)
    add_subdirectory(mcp)
    # Tools › AI Agents: the HTTP endpoint inside the app and its panel
    target_sources(MotionStudio PRIVATE src/ui/McpPanel.cpp)
    target_link_libraries(MotionStudio PRIVATE MotionStudioMcpLocal)
    target_compile_definitions(MotionStudio PRIVATE MS_MCP)
endif()
