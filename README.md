<p align="center">
  <img src="icon-1024x1024.png" width="120" alt="MotionStudio icon">
</p>

<h1 align="center">MotionStudio</h1>

<p align="center">
  A desktop app for building digital twins of machines — robots, conveyors, stations — and running them: signal-driven sequences, sensors, part flow and MuJoCo physics, controllable from Python, C++ and Kotlin.
</p>

<p align="center">
  <a href="https://pypi.org/project/motionstudio-api/"><img src="https://img.shields.io/pypi/v/motionstudio-api?label=PyPI" alt="PyPI"></a>
  <a href="https://central.sonatype.com/artifact/io.github.zahid4kh/motionstudio"><img src="https://img.shields.io/maven-central/v/io.github.zahid4kh/motionstudio?label=Maven%20Central" alt="Maven Central"></a>
  <a href="https://github.com/zahid4kh/motionstudio/releases/tag/v0.3.0"><img src="https://img.shields.io/badge/C%2B%2B-v0.3.0-blue" alt="C++ release"></a>
  <a href="https://zahid4kh.github.io/motionstudio/"><img src="https://img.shields.io/badge/Kotlin%20docs-Dokka-7F52FF" alt="Kotlin API docs"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-MIT-green" alt="MIT license"></a>
</p>

<p align="center">
  <a href="https://buymeacoffee.com/zahidkh"><img src="https://img.shields.io/badge/Buy%20Me%20A%20Coffee-ffdd00?style=for-the-badge&logo=buy-me-a-coffee&logoColor=black" alt="Buy Me A Coffee"></a>
</p>

---

<p align="center">
  <img src="media/robot-cell.png" alt="The 6-axis robot cell template: a guarded enclosure with an infeed belt, a robot, an outfeed belt and sensors">
</p>

MotionStudio lets you build a machine out of primitive bodies or imported CAD parts, add revolute and prismatic joints and actuators, and program how it moves with signals, expressions and operation sequences. Press Play and the logic runs as a PLC-style scan: parts are fed in, sensors see them, robots pick them up and belts carry them away. A program, or a PLC or HMI over OPC UA or Modbus TCP, can drive the same model from outside.

It targets the workflow of a mechanical or automation engineer trying out how a machine moves before it exists: conveyors, robot arms, linear axes, pick-and-place cells, whole stations from STEP.

<p align="center">
  <img src="media/sequence-running.png" alt="The robot cell running: the PickPlace sequence's operations with their state and a timing chart">
</p>

## Features

### Modelling

- **3D editor** — orbit camera, ortho/perspective, view cube, translate gizmo, hierarchy with drag & drop and grouping, properties inspector, undo/redo of every edit
- **STEP import** — CAD assemblies (`.step`/`.stp`) via OpenCASCADE, keeping the part tree; multi-body parts are split into their solids, Z-up models stood upright
- **Joints and actuators** — revolute (optionally continuous) and prismatic, axes picked on the model's faces and edges, coupled joints, position or speed control with trapezoidal profiles
- **Assembly tools** — mates (flush, concentric, insert …), measure, section view, hide and see-through parts
- **Component library** — drop-in belts, sensors, a gantry, a turntable, a gripper, bins
- **URDF / MJCF** — import robot descriptions and export a scene to either

### Automation

- **Signals** — inputs, internal flags, derived formulas and sensors (light beam, zone, distance, position)
- **Sequences** — operations with predecessors, parallel branches, start conditions and actions: moves, taught poses, straight-line MoveL, grip/release, waits, walking
- **Part flow** — sources feed copies of a part, sinks take them away
- **Runtime** — buttons, watch list, signal trace, operation status, Gantt timing with the critical path, interference check
- **Recording** — scrub back through a run and export it as MP4 or GIF
- **Modbus TCP server** — connect a real or soft PLC to the twin's signals
- **OPC UA server** — every signal, actuator, sequence and part flow value as a named, typed node for PLCs and HMIs (TwinCAT, CODESYS, UaExpert, FUXA …), inputs writable, Play/Pause/Reset methods; a built-in **OPC UA client** panel browses, watches and writes any server's values, MotionStudio's own or a PLC's

### Physics

- **MuJoCo** — opt in per object for gravity, collisions and contact; conveyor belts move parts by surface velocity, actuated joints follow the automation exactly

### Robots

- **Robot Builder & Analyzer** — SCARA, palletizer or 6-axis from 28 presets and your own dimensions, 16 end effectors, a live dimensioned drawing; workspace, reach, DH parameters, dexterity and singularities of any robot
- **Humanoids** — build one from 7 presets; it walks ahead, sideways, turning, to a marker or along a path; record motions and train a small model on them

<p align="center">
  <img src="media/robot-builder.png" width="760" alt="The Robot Builder: a 6-axis robot's dimensions, end effector and dimensioned side view">
</p>

## Robot API

Programs drive a running MotionStudio over TCP (**Tools › Robot API**, port 5800), or run headless with `motionstudio-server`: move robots in joint moves and straight lines, go to taught poses, walk humanoids, read and write signals, wait for conditions, and **build whole scenes from code** — import CAD, add joints, belts, physics, sensors, sequences and part flow, then save.

| Language | Get it | Docs |
| --- | --- | --- |
| Python 3.8+ | `pip install motionstudio-api` (imported as `motionstudio`) | [api/python](api/python/README.md) |
| Kotlin / JVM 17+ | `implementation("io.github.zahid4kh:motionstudio:0.3.0")` | [API reference](https://zahid4kh.github.io/motionstudio/) · [api/kotlin](api/kotlin/README.md) |
| C++17 | CMake FetchContent from the [v0.3.0 release](https://github.com/zahid4kh/motionstudio/releases/tag/v0.3.0) | [api/cpp](api/cpp/README.md) |

```python
import motionstudio

with motionstudio.connect() as studio:      # localhost:5800
    robot = studio.robot("Robot")         # by name, or robot() if there is only one
    start = robot.pose()
    robot.move_l(start.offset(y=-150))      # 150 mm lower, in a straight line
    robot.move_by(x=200, speed=200)
    robot.home()
```

The wire protocol (one JSON object per line) is in [api/PROTOCOL.md](api/PROTOCOL.md), so any language with sockets can talk to it. [api/python/examples/sorting_station.py](api/python/examples/sorting_station.py) rebuilds a whole sorting station from a STEP file through the API.

## AI agents (MCP)

AI agents work in MotionStudio through the [Model Context Protocol](https://modelcontextprotocol.io): Claude Code, Claude Desktop, Cursor, VS Code, Codex, Antigravity and any other MCP client. About 150 tools cover the whole app:

- build scenes from CAD;
- add joints, physics, sensors and sequences;
- run and debug the simulation;
- move robots and walk humanoids;
- connect PLCs;
- take screenshots of the 3D view.

**Tools › AI Agents (MCP)** writes the setup for your agent and shows what agents do. For example, in Claude Code:

```bash
claude mcp add motionstudio -- /path/to/motionstudio-mcp      # the program next to MotionStudio
```

The agent starts `motionstudio-mcp`, which drives the open app through the Robot API, or opens the app or a headless engine itself. The app can also serve MCP over HTTP at `http://127.0.0.1:5801/mcp`. See [mcp/README.md](mcp/README.md) for every client and [mcp/TOOLS.md](mcp/TOOLS.md) for the tools.

## Building

Requirements:

- CMake ≥ 3.20, a C++20 compiler
- Qt 6 (Core, Gui, Widgets, OpenGL, OpenGLWidgets, Concurrent, Network, Xml)
- Python 3 at build time: the OPC UA library ([open62541](https://www.open62541.org/)) is fetched and built by CMake and linked into the app under its own license, MPL-2.0 (`-DMOTIONSTUDIO_OPCUA=OFF` leaves it out)
- [MuJoCo 3.10.0](https://github.com/google-deepmind/mujoco/releases) extracted to `~/mujoco-3.10.0` (optional — without it the simulation is kinematic only)
- OpenCASCADE (optional — enables STEP import): `libocct-data-exchange-dev`, `libocct-ocaf-dev`, `libocct-modeling-algorithms-dev`

```bash
# Build and run
./run.sh

# Manual build
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)

# Run (MuJoCo must be on LD_LIBRARY_PATH)
LD_LIBRARY_PATH=~/mujoco-3.10.0/lib ./build/MotionStudio

# Headless server for the Robot API (and OPC UA with --opcua)
LD_LIBRARY_PATH=~/mujoco-3.10.0/lib ./build/motionstudio-server templates/robot_cell.mstudio --opcua
```

Override the MuJoCo location with `-DMUJOCO_ROOT=<path>` or the `MUJOCO_ROOT` env var. MuJoCo and OpenCASCADE are detected at build time; the features that need them compile out when they are missing.

### Building on Windows

Prerequisites:

- Visual Studio 2022 or newer (Build Tools or Community) with the **Desktop development with C++** workload. It brings MSVC, the Windows SDK, CMake and Ninja.
- Qt 6 for **MSVC 2022 64-bit** with **Qt SVG** (Qt Online Installer). Tested with Qt 6.11.3.
- Python 3 from python.org with "Add to PATH" ticked (open62541 needs it when CMake configures).
- Git for Windows. Clone to a short path outside OneDrive, e.g. `D:\motionstudio`: building inside OneDrive is slow and runs into locked files.
- Optional: [MuJoCo 3.10.0](https://github.com/google-deepmind/mujoco/releases) (`mujoco-3.10.0-windows-x86_64.zip`) extracted to `%USERPROFILE%\mujoco-3.10.0` (or anywhere, with `MUJOCO_ROOT` set to it). Without it the simulation is kinematic only.
- Optional: OpenCASCADE 7.9.3 for STEP import (below).

Open **x64 Native Tools Command Prompt** or **Developer PowerShell for VS** from the Start menu, then:

```powershell
cd D:\motionstudio
$env:MS_QT_DIR = "C:\Qt\6.11.3\msvc2022_64"     # your Qt kit folder
$env:MUJOCO_ROOT = "$env:USERPROFILE\mujoco-3.10.0"  # optional

cmake --preset windows-release      # Ninja, RelWithDebInfo, into build\
cmake --build build

# Run: Qt's and MuJoCo's DLLs must be found (this session only)
$env:PATH = "$env:MS_QT_DIR\bin;$env:MUJOCO_ROOT\bin;$env:PATH"
build\MotionStudio.exe

# Tests (exit code 0 = all passed; an optional name filter narrows them)
build\MotionStudioTests.exe
```

CMake copies `mujoco.dll` next to the programs. To keep your paths out of the shared preset, put them in a `CMakeUserPresets.json` (not committed) with a preset that inherits `windows-release` and sets `MS_QT_DIR`, `MUJOCO_ROOT` and `MS_OCCT_DIR` under `"environment"`.

#### OpenCASCADE (STEP import)

MotionStudio uses the official prebuilt **OpenCASCADE 7.9.3** for Windows:

1. Open https://github.com/Open-Cascade-SAS/OCCT/releases/tag/V7_9_3.
2. Download `opencascade-7.9.3-vc14-64-combined.zip` (about 250 MB).
3. Extract it anywhere outside OneDrive, e.g. `D:\occt-7.9.3-official`.
4. Set `MS_OCCT_DIR` to the extracted `opencascade-7.9.3-vc14-64` folder, e.g. `$env:MS_OCCT_DIR = "D:\occt-7.9.3-official\opencascade-7.9.3-vc14-64"`. A folder with just `inc\`, `lib\` and `bin\` (OCCT's DLLs plus the third-party ones) works too.
5. Delete `build\` (or `build\CMakeCache.txt`) and configure again. CMake must print `OpenCASCADE 7.9.3 found`.
6. If it says "OpenCASCADE not found", check that these exist: `%MS_OCCT_DIR%\inc\Standard.hxx`, `%MS_OCCT_DIR%\inc\STEPCAFControl_Reader.hxx`, and `%MS_OCCT_DIR%\win64\vc14\lib\TKDESTEP.lib` (or `%MS_OCCT_DIR%\lib\TKDESTEP.lib`).

On Windows STEP import is a plugin, `MotionStudioStep.dll`, built next to the programs. The app loads it when STEP import is first used, so it starts without OpenCASCADE. A dev build finds OCCT's DLLs in the folders CMake found, without `PATH`. Set `MS_NO_DEV_OCCT=1` to see the app as a user without OpenCASCADE would. Release builds configure with `-DMOTIONSTUDIO_DEV_OCCT=OFF`. `-DMOTIONSTUDIO_STEP_PLUGIN=OFF` links OCCT in, as on Linux.

Users get OpenCASCADE from inside the app: **Tools › STEP Import Support** (or the first STEP import) downloads the pinned version (`cmake/OcctRuntime.cmake`), checks its SHA-256 and installs the DLLs it needs into `%LOCALAPPDATA%\MotionStudio\components\occt\<version>`. `motionstudio-server` finds it there as well, or takes `--occt <dir>`. To use a mirror, set the `occt/downloadUrl` setting; the pinned hash still applies.

Video export (MP4, GIF) needs ffmpeg. On Windows the Export Video dialog offers **Download ffmpeg**: an LGPL build from [FFmpeg-Builds](https://github.com/BtbN/FFmpeg-Builds), pinned in `cmake/FfmpegRuntime.cmake` (URL, SHA-256, size). The app keeps `ffmpeg.exe`, its DLLs and the licence in `%LOCALAPPDATA%\MotionStudio\components\ffmpeg\<version>` and looks there before `PATH`. The `ffmpeg/downloadUrl` setting points it at a mirror. The pin uses a month-end build, which FFmpeg-Builds keeps for about two years, so move the pin forward before then.

The tests write their STEP files with OCCT directly, so to run `MotionStudioTests` put OCCT's DLL folders on `PATH`:
- `%MS_OCCT_DIR%\win64\vc14\bin`;
- under `3rdparty-vc14-64`, the `bin` folders of `tbb-…`, `jemalloc-…`, `freetype-…`, `freeimage-…` and `ffmpeg-…`, plus `openvr-…\bin\win64`.

For a folder with everything in `bin\`, `%MS_OCCT_DIR%\bin` is enough.

If you already use vcpkg, `vcpkg install opencascade:x64-windows` works as well; it is found through its CMake package. Then point the app at vcpkg's `installed\x64-windows` folder with the `occt/dir` setting. `-DMOTIONSTUDIO_STEP=OFF` builds without STEP import.

#### Windows packages

The installer is per user (no administrator rights, `%LOCALAPPDATA%\Programs\MotionStudio`) and brings Qt, MuJoCo and the MSVC runtime with it. Build it from a Developer PowerShell for VS, with Qt's `bin` folder on `PATH`:

```powershell
# 1. A release build that doesn't look in this PC's OpenCASCADE folder
cmake --preset windows-release -B build-release -DCMAKE_BUILD_TYPE=Release -DMOTIONSTUDIO_DEV_OCCT=OFF
cmake --build build-release

# 2. The program folder: programs, MotionStudioStep.dll, mujoco.dll, licences
cmake --install build-release --component MotionStudio --prefix windows\stage

# 3. Qt's DLLs and plugins (the SVG icon engine and the TLS backend must be there)
windeployqt --release --no-translations --no-compiler-runtime windows\stage\MotionStudio.exe windows\stage\motionstudio-server.exe

# 4. The MSVC runtime and OpenMP next to them (OpenCASCADE's FreeImage needs vcomp140.dll)
copy "$env:VCToolsRedistDir\x64\Microsoft.VC*.CRT\*.dll" windows\stage
copy "$env:VCToolsRedistDir\x64\Microsoft.VC*.OpenMP\*.dll" windows\stage

# 5. The installer (Inno Setup 6), version as in CMakeLists.txt's project()
iscc /DAppVersion=0.1.0 /DSourceDir=$PWD\windows\stage /DOutputDir=$PWD\windows\dist windows\MotionStudio.iss
```

The result is `windows\dist\MotionStudio-<version>-setup.exe`. A zip of `windows\stage` works as a portable copy. Add `/DOcctDir=<extracted OCCT runtime pack>` to `iscc` for an offline installer with an optional "STEP import support" task. Without it, the app offers the OpenCASCADE download the first time STEP import is used.

The installer isn't code-signed yet, so Windows SmartScreen warns when it starts: click **More info › Run anyway**.

## Quick start

The fastest way in is a template: **File › Open Template…**, pick one (the 6-axis robot cell, a sensor & gripper cell, a part flow cell, a humanoid patrol, an indexing table, a pick & place arm, a pendulum, a solar system …), press **Play**, and switch **Start** ON in **Automation › Runtime** (Ctrl+J opens the panel).

To build one yourself — objects added while something is selected become its children, and joints connect a parent to a child:

1. `+ Cube` → Base; select Base → `+ Cylinder` → Arm1; select Arm1 → `+ Cylinder` → Arm2 (lift each with Position Y)
2. Select Arm1 → `Add Joint` → `Add Actuator` (**J1**); select Arm2 → `Add Joint` → `Add Actuator` (**J2**)
3. **Automation › Signals** → `+ Input` → `Start`
4. **Automation › Sequences** → `+`, set *Start when* = `Start`, tick *Loop*
5. `+ Operation › Move` J1 → `60`, then `Move` J2 → `-45`, then `Move` J1 → `0`
6. `▶ Play`, then switch **Start** ON in **Automation › Runtime**

The in-app guide (**Help**, F1) covers every panel and operation; [USAGE.md](USAGE.md) has the toolbar reference, camera controls and a joint axis cheat sheet.

## Architecture

`MainWindow` owns a shared `SceneGraph`, the single source of truth for all scene data including the automation definitions, and wires it up to:

- a `Viewport` (OpenGL 3.3 renderer)
- a `SimulationEngine`, which runs the `AutomationEngine` scan cycle and adds MuJoCo physics when rigid bodies are present
- `HierarchyPanel`, `PropertiesPanel` and `AutomationPanel` (the Qt UI)
- an `UndoManager` (whole-scene snapshot undo/redo)
- an `ApiServer` (the Robot API), a `ModbusServer` and an `OpcUaServer`
- an MCP endpoint for AI agents (`mcp/`), which drives the same Robot API

Everything without widgets or OpenGL builds as the static library `MotionStudioCore`, shared by the app, `motionstudio-server` and the tests. Projects round-trip to `.mstudio` JSON files via `ProjectSerializer`.

Tests: `cmake -B build -DMOTIONSTUDIO_TESTS=ON`, then `./build/MotionStudioTests` (headless engine tests); each API library has live tests against `motionstudio-server`.

## Status

MotionStudio is an actively developed hobby project, not production software. Expect rough edges.

Development is AI-assisted, with features planned and reviewed deliberately rather than churned out — the goal is a tool that's actually coherent to use, not just one that accumulates checkboxes.

## License

[MIT](LICENSE)

MotionStudio builds on [MuJoCo](https://mujoco.org) (Apache 2.0), [open62541](https://www.open62541.org/) (MPL-2.0), [Open CASCADE Technology](https://dev.opencascade.org) (LGPL-2.1 with the OCCT exception, loaded as separate DLLs) and Qt (LGPL v3). [windows/licenses/THIRD_PARTY_NOTICES.txt](windows/licenses/THIRD_PARTY_NOTICES.txt) lists everything shipped on Windows, with the licence texts next to it.
