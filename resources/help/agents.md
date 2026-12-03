# AI Agents (MCP)

AI agents such as Claude Code, Claude Desktop, Cursor, VS Code with Copilot, Codex and Antigravity can work in MotionStudio for you. Ask in plain words, for example "build a pick and place cell with a 6-axis robot and a conveyor", "why does the sequence stop after the second part?" or "move the robot 100 mm up and take a screenshot". The agent then calls MotionStudio's tools and you watch the model change.

They connect through **MCP**, the Model Context Protocol. MotionStudio offers about 150 tools: projects and CAD import, objects and joints, signals, sensors and sequences, the simulation and its timeline, robot moves, walking, motion clips, the robot and humanoid builders, Modbus and OPC UA, and the 3D view with screenshots.

## Set an agent up

1. Open **Tools › AI Agents (MCP)**.
2. Pick your agent under **Connect an agent**.
3. Keep **Local program** (recommended), press **Copy** and do what the line above the box says: run the command in a terminal, or paste the text into the agent's settings file.
4. Restart the agent if it was open, and ask it something about MotionStudio.

The local program is `motionstudio-mcp`, installed next to MotionStudio. The agent starts it. It drives this app through the [Robot API](help:api), so keep **Tools › Robot API** on (it is on by default, port 5800). If MotionStudio isn't open, the agent can open it for you, or run a headless engine without a window for batch work.

## Connect by URL instead

Some agents prefer a URL. Then MotionStudio itself is the MCP server:

1. Under **MCP server in the app**, tick **Serve on port** (5801 by default).
2. Pick **This app's URL (HTTP)** and copy the setup. The address is `http://127.0.0.1:5801/mcp`.

The status bar shows `MCP :5801 · 1 agent` while agents are connected. The server starts again with the app until you untick it.

**Other computers** lets agents on the network connect. Anyone on the network could then drive the model, so also set a **token**. Agents must then send it as `Authorization: Bearer <token>`; the copied setup includes it.

## Choose what agents may do

**Tools agents get** lists the toolsets. Untick the ones an agent doesn't need: a short list helps agents choose well. **Read only** lets agents look at everything but change nothing.

| Toolset | What it covers |
|---|---|
| project | Open, save, import CAD, templates, components, help |
| objects | The scene tree, adding and moving objects, measuring, ray casts |
| mechanics | Joints, rigid bodies, belts, assembly mates |
| automation | Signals, sensors, poses, sequences, part sources and sinks, expressions |
| simulation | Play, pause, reset, step, sequence status, the timeline, collisions |
| robots | Joint and tool moves, tool poses |
| walking | Humanoids: walk, walk to, paths, footsteps |
| motions | Takes and motion clips, training motion models |
| builders | The Robot and Humanoid Builders, robot analysis |
| io | Modbus TCP and OPC UA servers, the OPC UA client |
| view | Screenshots, the camera, section view, selection, undo, panels, video export |

The toolsets apply to agents connected by URL at once. For the local program they are part of the copied setup, so copy it again after changing them.

## Watch what agents do

**Activity** lists every request agents and programs send: the time, who sent it, the request and its result. Agents' edits also show in the status bar. Everything an agent changes can be undone with **Edit › Undo**, as if you had done it yourself.

Agents follow the same rules as you:

- They can't change the model while the simulation runs; they reset it first.
- They never throw away unsaved work unless you agree.
- Units are mm, degrees and seconds, and Y is up.

## Tips

- Start with a question about what is open: "explain this scene".
- Agents check their work with screenshots. You can ask for one at any time: "show me the robot from the front".
- Agents offer prompts for common jobs: build a twin from a STEP file, debug the simulation, connect a PLC.
- Everything the tools do is also in the [Robot API](help:api) for your own programs.
