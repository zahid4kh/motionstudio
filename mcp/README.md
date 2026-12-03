# MotionStudio for AI agents (MCP)

AI agents can build, run and inspect MotionStudio models through the [Model Context Protocol](https://modelcontextprotocol.io). Ask an agent in plain words, such as "import this STEP file and make the conveyor move" or "why does the sequence stop?", and it calls MotionStudio's tools while you watch.

About 150 tools cover:

- projects and CAD import;
- objects, joints, physics and assembly mates;
- signals, sensors, sequences and part flow;
- the simulation, its timeline and collisions;
- robot moves, walking humanoids and motion clips;
- the Robot and Humanoid Builders;
- Modbus and OPC UA;
- the 3D view, with screenshots that come back as images.

[TOOLS.md](TOOLS.md) lists every tool.

## Two ways to connect

| | Local program (stdio) | The app's URL (HTTP) |
|---|---|---|
| What runs | `motionstudio-mcp`, started by the agent | an MCP server inside MotionStudio |
| How it reaches MotionStudio | the [robot API](../api/PROTOCOL.md) on port 5800 (Tools › Robot API, on by default) | in process |
| When MotionStudio isn't open | the agent can open the app (`studio_launch_app`) or start a headless engine (`studio_start_headless`) | — |
| Address | — | `http://127.0.0.1:5801/mcp` (Streamable HTTP) |
| Turn on | nothing to do | **Tools › AI Agents (MCP)** › *Serve on port* |

The local program is the default choice. **Tools › AI Agents (MCP)** in the app writes the setup for each agent below, with this computer's paths filled in, and logs what agents do.

## Setup

Replace `/path/to/motionstudio-mcp` with the program. It sits next to MotionStudio: `build/motionstudio-mcp` in a build tree, `C:\Program Files\MotionStudio\motionstudio-mcp.exe` on Windows, and `/usr/bin/motionstudio-mcp` from the Debian package.

**Claude Code**

```bash
claude mcp add motionstudio -- /path/to/motionstudio-mcp
claude mcp add --transport http motionstudio http://127.0.0.1:5801/mcp          # or by URL
```

**Claude Desktop**: in `claude_desktop_config.json` (Settings › Developer › Edit Config):

```json
{ "mcpServers": { "motionstudio": { "command": "/path/to/motionstudio-mcp", "args": [] } } }
```

**Cursor**: in `~/.cursor/mcp.json`:

```json
{ "mcpServers": { "motionstudio": { "command": "/path/to/motionstudio-mcp", "args": [] } } }
```

**VS Code (Copilot)**: in `.vscode/mcp.json`:

```json
{ "servers": { "motionstudio": { "type": "stdio", "command": "/path/to/motionstudio-mcp", "args": [] } } }
```

**Codex**

```bash
codex mcp add motionstudio -- /path/to/motionstudio-mcp
codex mcp add motionstudio --url http://127.0.0.1:5801/mcp                       # or by URL
```

**Antigravity**

```bash
agy mcp add motionstudio /path/to/motionstudio-mcp
agy mcp add motionstudio http://127.0.0.1:5801/mcp                               # or by URL
```

Any other MCP client works the same way: start the program (stdio), or connect to the URL.

## Options

```
motionstudio-mcp [--host 127.0.0.1] [--port 5800]       where the robot API is
                 [--toolsets a,b,…] [--exclude tool,…]  offer fewer tools
                 [--read-only]                           only tools that change nothing
                 [--max-wait 30]                         seconds a move waits before answering with its motion id
                 [--app <path>] [--server <path>]        the programs studio_launch_app / studio_start_headless start
                 [--list-tools] [--list-toolsets]
```

Toolsets:

| Toolset | What it holds |
|---|---|
| `session` | connecting: status, open the app, start a headless engine (always on) |
| `project` | open, save, import CAD, export URDF/MJCF, templates, components, help, check |
| `objects` | the scene tree, adding and moving objects, measuring, ray casts |
| `mechanics` | joints, actuators, couplings, rigid bodies, belts, assembly mates |
| `automation` | signals, sensors, poses, sequences, part sources and sinks, expressions |
| `simulation` | play, pause, reset, step, wait; sequence and runtime status, sensors, the timeline, collisions |
| `robots` | joint and tool moves, tool poses |
| `walking` | humanoids: walk, walk to, paths, footsteps |
| `motions` | takes and motion clips, training motion models |
| `builders` | the Robot and Humanoid Builders, robot analysis |
| `io` | Modbus TCP and OPC UA servers, the OPC UA client |
| `view` | screenshots, camera, section view, selection, undo, panels, video export |

The view tools need the app window. A headless engine answers them with `not_available`.

## What else the server offers

- **Resources**:
  - `motionstudio://protocol` is the robot API reference.
  - `motionstudio://scene`, `…/scene/objects`, `…/scene/robots` and `motionstudio://automation` are live views of the model.
  - `motionstudio://object/{id}` is one object.
  - `motionstudio://templates`, `…/components` and `…/presets/robots|humanoids` are the shipped catalogues.
  - `motionstudio://help/{topic}` is the built-in guide.
- **Prompts**: `build_twin_from_step`, `debug_simulation`, `connect_plc`, `explain_scene` and `move_robot`.
- **Long calls**:
  - Moves wait until done, up to `--max-wait`. After that they answer with the motion id, and `motion_wait` picks it up.
  - Progress notifications follow the move.
  - Cancelling a call stops its motion.
- **Errors** come back as tool errors. Each has the API's code and a hint, such as "call sim_reset first" or "the open project has unsaved changes".

## Security

- Both ways only listen on this computer by default.
- The HTTP endpoint refuses web pages from other sites (it checks `Origin`).
- **Other computers** in the panel opens the endpoint to the network. Set a token with it: agents then send `Authorization: Bearer <token>`.
- Agents can't change the model while it simulates.
- `scene_new`, `scene_open` and `template_open` refuse to drop unsaved work unless the agent passes `discard: true`. The instructions tell agents to ask the user first.
- Every edit can be undone in the app.

## Building and testing

`motionstudio-mcp` builds with the rest (CMake option `MOTIONSTUDIO_MCP`, on by default) and needs only Qt Core and Network.

```bash
cmake -B build -DMOTIONSTUDIO_TESTS=ON && cmake --build build -j$(nproc)
./build/mcp/McpTests            # protocol, catalogue, moves, resources, HTTP, stdio end to end
```

Layout of `src/`:

- `McpServer` is the JSON-RPC engine. It doesn't depend on the transport.
- `Tools*.cpp` hold the catalogue. Each tool is one robot API method.
- `Session` holds the bridge's `studio_*` tools.
- `StdioTransport` and `HttpTransport` are the transports.
- `TcpBackend` and `LocalBackend` reach the robot API over a socket or in process.
- `AppHost` is the app's endpoint.

Every new robot API method needs a tool; `McpTests` checks it.
