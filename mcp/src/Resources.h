#pragma once

namespace mcp {
class McpServer;
// The protocol document and live views of the scene (Resources.cpp)
void addStandardResources(McpServer& server);
// Guided workflows (Prompts.cpp)
void addStandardPrompts(McpServer& server);
} // namespace mcp
