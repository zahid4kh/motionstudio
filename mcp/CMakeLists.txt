# MotionStudio for AI agents: a Model Context Protocol server.
#   MotionStudioMcp   the protocol, tool catalog and transports (Qt Core + Network only)
#   motionstudio-mcp  the stdio server agents start; it drives the app (or a
#                     headless motionstudio-server) through the robot API
#   McpTests          its tests (with MOTIONSTUDIO_TESTS)

add_library(MotionStudioMcp STATIC
    src/Backend.h
    src/McpServer.cpp
    src/Tools.cpp
    src/ToolsApi.cpp
    src/TcpBackend.cpp
    src/Session.cpp
    src/StdioTransport.cpp
    src/Resources.cpp
    src/Prompts.cpp
    mcp.qrc
)
target_include_directories(MotionStudioMcp PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
set_target_properties(MotionStudioMcp PROPERTIES AUTOMOC ON AUTORCC ON)
motionstudio_target_options(MotionStudioMcp)
target_link_libraries(MotionStudioMcp PUBLIC Qt6::Core Qt6::Network)

add_executable(motionstudio-mcp main.cpp)
target_link_libraries(motionstudio-mcp PRIVATE MotionStudioMcp)
motionstudio_target_options(motionstudio-mcp)
motionstudio_runtime_dlls(motionstudio-mcp)
target_compile_definitions(motionstudio-mcp PRIVATE MS_VERSION="${PROJECT_VERSION}")
# Next to MotionStudio and motionstudio-server, so each finds the others
set_target_properties(motionstudio-mcp PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
if(WIN32)
    install(TARGETS motionstudio-mcp RUNTIME DESTINATION . COMPONENT MotionStudio)
endif()

# The robot API in the same process (the app's HTTP endpoint, the tests)
add_library(MotionStudioMcpLocal STATIC src/LocalBackend.cpp src/HttpTransport.cpp src/AppHost.cpp)
set_target_properties(MotionStudioMcpLocal PROPERTIES AUTOMOC ON)
motionstudio_target_options(MotionStudioMcpLocal)
target_link_libraries(MotionStudioMcpLocal PUBLIC MotionStudioMcp MotionStudioCore)

if(MOTIONSTUDIO_TESTS)
    add_executable(McpTests tests/main.cpp)
    target_link_libraries(McpTests PRIVATE MotionStudioMcpLocal)
    motionstudio_target_options(McpTests)
    motionstudio_runtime_dlls(McpTests)
    target_compile_definitions(McpTests PRIVATE MS_VERSION="${PROJECT_VERSION}"
        MS_BUILD_DIR="${CMAKE_BINARY_DIR}")
endif()
