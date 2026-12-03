# MotionStudio MCP tools

Every tool `motionstudio-mcp` offers, by toolset. Generated with `./build/motionstudio-mcp --list-tools > mcp/TOOLS.md`; regenerate it when tools change. The in-app HTTP endpoint offers the same tools, except that `session` holds only `studio_status` there.


### session

Connecting to MotionStudio: status, open the app, start a headless engine.

| Tool | What it does |
|---|---|
| `studio_status` | Where these tools are connected (the MotionStudio app, or a headless engine this server started), whether it answers, and if so: version, app window or not, the open project, the simulation's state, what the scene holds. |
| `studio_connect` | Points the tools at a MotionStudio robot API on another port or computer (Tools › Robot API in the app; default 127.0.0.1:5800). |
| `studio_launch_app` | Starts the MotionStudio app window (optionally with a project) and connects to it once its robot API answers. |
| `studio_start_headless` | Starts motionstudio-server (the simulation without a window) on a free port and connects the tools to it: for batch work, tests and CI, when no one needs to watch. |
| `studio_stop_headless` | Stops the motionstudio-server this server started (unsaved changes in it are lost) and points the tools back at the app's address. |

### project

Projects: open, save, import CAD, export URDF/MJCF, templates, components, help, check.

| Tool | What it does |
|---|---|
| `app_capabilities` | Version, whether this is the app window or the headless engine, and which optional parts work: STEP import (OpenCASCADE), physics (MuJoCo), OPC UA, video export, plus every API method. |
| `app_message` | Shows a short note in the MotionStudio status bar, so the user sees what you are doing ("Adding the conveyor"). |
| `scene_info` | The project file, the number of objects, the top-level objects, robots, joints with their actuators, and the names of signals, sensors, sequences, poses, sources, sinks and motions. |
| `scene_check` | Validates the scene's automation: {ok, problems}. |
| `scene_new` | Replaces the open scene with an empty one. |
| `scene_open` | Opens a .mstudio project (a path on the computer running MotionStudio) and returns scene_info. |
| `scene_save` | Saves the scene as a .mstudio project. |
| `scene_import` | Imports a file into the scene: STEP (.step/.stp; its assembly becomes objects, multi-body parts are split, colours kept; taken as Z-up and stood upright unless upAxis is "y"), URDF (.urdf), MJCF (.xml), or another MotionStudio project (.mstudio, merged in). |
| `template_list` | The templates MotionStudio ships with (working automation examples): {id, name, description}. |
| `component_list` | Ready-made components (grippers, conveyors, sensors, turntables …) that can be inserted into a scene. |
| `help_topics` | The topics of MotionStudio's built-in guide (the same as Help › F1). |
| `help_get` | A topic of the built-in guide as Markdown: how features work, operation types, expressions, recipes. |
| `scene_export` | Writes the scene as a robot description: URDF (.urdf) or MJCF (.xml, MuJoCo), with a meshes/ folder of STL files next to it. |
| `template_open` | Replaces the scene with a shipped template (template_list): a working example to learn from or start with. |
| `component_insert` | Adds a library component (component_list: grippers, conveyors, sensors …) with its joints, actuators and sensors; clashing names get a suffix. |

### objects

Scene objects: list, add, move, group, bounds, CAD features, measuring, ray casts.

| Tool | What it does |
|---|---|
| `scene_objects` | Objects in tree order: [{id, name, path, type, parent}]. |
| `object_get` | {id, name, path, type, parent, children, position (in the parent), world, size, color, opacity, hidden, joint?, body?, belt?}. |
| `object_add` | Adds a frame (an empty, unscaled frame to build on and hang joints from), box, cylinder, sphere, capsule or basket. |
| `object_set` | Renames, moves, re-parents (keeping its place in the world and its joint), resizes, recolours, fades or hides an object. |
| `object_remove` | Removes the object and everything below it (with their joints). |
| `object_group` | Puts objects under a new frame at the middle of their box, under their deepest common parent. |
| `object_duplicate` | Copies an object with its children, joints and actuators (renamed so names stay unique), then applies the changes given (like object_set). |
| `object_bounds` | {min, max, center, size} in mm, axis-aligned in `frame` (default world), including children unless children is false. |
| `object_features` | Recognised geometry on a CAD part, to place joints and sensors: round edges (circle: centre, axis, radius), round faces (cylinder: axis through the middle, radius, length), straight edges (line) and flat faces (plane: centre and normal). |
| `scene_raycast` | What a ray from a point along a direction hits first: {hit, object, id, distance (mm), point}. |
| `measure_distance` | Distance between two objects' origins (or points {x, y, z} mm in the world): {distance, delta}, and for two objects the gap between their world bounding boxes (0 when they overlap). |
| `object_show_all` | Shows every hidden object (only below `under` if given). |

### mechanics

Joints, actuators, couplings, rigid bodies, conveyor belts, assembly mates.

| Tool | What it does |
|---|---|
| `joint_add` | Makes `child` move relative to `parent` about (revolute) or along (prismatic) an axis. |
| `joint_get` | {name, type, unit, parent, child, axis, pivot, min, max \| continuous, value, actuator {name, mode, speed, acceleration, enabled, target?, active?} \| null, follows?}. |
| `joint_set` | Changes a joint's axis, pivot, limits, start value, actuator or coupling. |
| `joint_remove` | Removes a joint and its actuator; the part stays where it is. |
| `body_set` | Gives an object MuJoCo physics: it falls, collides, rides belts and can be gripped. |
| `belt_set` | Makes an object's top surface a conveyor belt that carries rigid bodies. |
| `joints_store_init` | Stores the joints' current values as their initial values (where they start on Play and return on Reset). |
| `joints_to_init` | Moves the joints back to their initial values (only one robot's with `robot`), without simulating. |
| `mate_add` | An assembly constraint: moves the `moving` part (or its subassembly) so its feature meets the `fixed` one: flush (planes together, offset = gap), concentric (axes on one line), insert (round edges: bolt in hole), coincident (points), parallel, perpendicular. |
| `mate_list` | Every mate with its features in world coordinates and whether it is satisfied. |
| `mate_set` | Changes a mate's type, aligned, offset (mm), enabled or name, and solves again. |
| `mate_remove` | Removes a mate; the parts stay where they are. |
| `assembly_solve` | Moves parts until every enabled mate holds; reports the ones that conflict. |

### automation

Signals, sensors, poses, sequences, part sources and sinks, expressions.

| Tool | What it does |
|---|---|
| `signal_list` | Every signal: [{name, kind (input/internal/derived/sensor), type (bool/int/real), writable, value}]. |
| `signal_get` | Any symbol's value: a signal (Start), an actuator's status (J1.pos, J1.moving), a sequence's (Cell.running), a source's count (Feeder.count). |
| `signal_set` | Writes an Input or Internal signal (applied at the next scan; starts the simulation if needed), like a PLC or an operator would. |
| `signal_wait_until` | Runs the simulation until an expression is true ("PartSeen && !Robot.moving"); returns {time}. |
| `signal_add` | Adds a signal: input (written from outside: PLC, operator, signal_set), internal (written by actions), or derived (an expression of others). |
| `sensor_add` | Adds a sensor with its signal: beam (a light barrier: true while the ray is blocked), distance (a laser: the distance in m, a real), zone (true while something is in a box), position (where the detected part is: .x .y .z .rx .ry .rz slots). |
| `pose_add` | Stores a named set of joint values (for moveToPose operations and robot_move_to_pose). |
| `sequence_add` | Adds the logic that runs on Play: a list of operations, each after the one before unless `after` says. |
| `sequence_get` | {name, loop, enable?, start?, operations} as stored: after as indices, values as expressions in automation units. |
| `source_add` | Makes copies of a template object while simulating: every `interval` seconds or on a rising `trigger`. |
| `sink_add` | A zone that takes parts away (copies and top-level rigid bodies that enter it). |
| `automation_remove` | Removes a signal, sensor, sequence, source, sink, pose or motion by name. |
| `automation_list` | The full definitions of signals (kind, type, initial value, expression, Modbus address), sensors (type, mount, ray or zone, what they detect, problems), poses (joint values, taught on a part), sequences (every operation), part sources and sinks, and motions. |
| `automation_get` | The definition of a signal, sensor, sequence, pose, source, sink, motion or actuator by name; `is` says which. |
| `expr_check` | Compiles an expression (or, with assignments: true, an action list like "Count = Count + 1; Busy = true") against the scene's symbols, before you put it in a sequence, binding or derived signal: {ok, error?, identifiers}. |
| `expr_symbols` | Every name an expression can use: signals, actuator slots (J1.pos, J1.moving, J1.target …), sequence slots (Cell.running, Cell.cycles …), source and sink counts, sensor position slots, with kind, type, writable and help. |
| `expr_functions` | The functions and operators the expression language has (trig in degrees, rising/falling edges …). |
| `expr_eval` | Evaluates an expression on the running automation (after sim_play or sim_step): {value, time}. |
| `signal_define` | Changes a signal's kind, type, initial value, expression, description or Modbus address, or renames it (expressions follow). |
| `sensor_set` | Changes a sensor in place: type, mount, ray (at, direction, range) or zone (at, size, bounds), what it detects, or its name. |
| `source_set` | Changes a source: template, interval (s) or trigger (expression), enable, max, whenClear, name. |
| `sink_set` | Changes a sink's zone, which source's copies it takes (null: any part), enable or name. |
| `sequence_set` | Changes loop, enable and start conditions or the name of a sequence, keeping its operations. |
| `pose_teach_on_part` | Stores where the robot's tool is now relative to a part. |

### simulation

Play, pause, reset, step, wait; sequence and runtime status, sensors, the timeline, collisions.

| Tool | What it does |
|---|---|
| `sequence_status` | A sequence's live state while simulating: state, cycles, last cycle time (s), the critical path of the last cycle (the operations that set its length) and each operation's state (waiting/running/done), why it waits (detail), start/end times and progress. |
| `runtime_status` | While simulating: the operations running now, runtime warnings (unreachable targets …), parts held by grippers, actuators moving, source and sink counts, and every sequence's state, cycles and last cycle time. |
| `sensor_read` | What a sensor sees in the scene right now (also while stopped): active, the object it detects, the distance (mm, ray sensors) and the part's pose (position sensors, mm/degrees in the sensor's frame). |
| `sim_step` | Runs exactly `count` scans (16 ms each) and pauses: to watch logic step by step. |
| `timeline_info` | Every scan since Play is recorded until Reset: {frames, duration (s), frame and time on display, scrubbing}. |
| `timeline_seek` | Shows a recorded moment in the scene (pauses the simulation): by time (s) or frame; live: true goes back to the latest scan. |
| `timeline_values` | The recorded values of symbols over time (a signal trace): {times, values: {name: [..]}}. |
| `interference_enable` | Turns the interference check between moving parts on or off (it starts with the next Play/Step from reset). |
| `interference_events` | Collisions the check found: pairs of objects with start/end times, and which collide now. |
| `sim_state` | {active (between Play/Step and Reset), running, time (s), speed}. |
| `sim_play` | Starts or resumes the simulation. |
| `sim_pause` | Pauses the simulation (it stays active: the scene still can't be edited). |
| `sim_reset` | Stops the simulation and puts everything back where it was before Play. |
| `sim_speed` | Sets how fast simulation time runs: 1 = real time, up to 20. |
| `sim_wait` | Runs the simulation for this many simulation seconds, then answers {time}. |

### robots

Robots: joints, tool poses, joint and linear moves.

| Tool | What it does |
|---|---|
| `scene_robots` | Every machine with actuated joints: [{name, path, joints, tools, walks}]. |
| `robot_info` | {name, path, joints: [{name, type, unit, value, min, max \| continuous, speed, acceleration}], tools, poses, walks}. |
| `robot_joints` | {actuator: value} in degrees or mm. |
| `actuator_get` | {name, unit, value} of any actuator in the scene, in degrees or mm. |
| `tool_pose` | Where the robot's tool is: {x, y, z, rx, ry, rz} (mm, degrees) in `frame`. |
| `robot_move_joints` | Moves actuators to values (degrees or mm), synchronised. |
| `robot_move_to_pose` | Moves the robot to a taught pose (robot_info lists its poses). |
| `robot_home` | Moves to the pose "<robot> Home", else "Home". |
| `tool_move_linear` | Moves the tool along a straight line (orientation turns evenly) to or by a target (mm, degrees; Y is up, so {"y": 50} with relative: true is 50 mm up). |
| `tool_move_joint` | Solves the target (trying several start configurations) and makes a synchronised joint move: the path is not straight, but it reaches places a straight line can't. |
| `robot_stop` | Stops the robot's motions (all motions without robot) at once; the joints brake and hold. |
| `actuator_run` | Runs an actuator continuously (a conveyor roller, a turntable): deg/s or mm/s; 0 stops. |
| `motion_status` | {motion, state (queued, running, done, failed, cancelled), progress 0–1, code?, error?}. |
| `motion_wait` | Waits until a motion ends; an error if it failed, was cancelled or the timeout (simulation s) ran out. |
| `motion_cancel` | Stops a motion; its joints brake and hold. |

### walking

Legged robots: walk, walk to, paths, footsteps.

| Tool | What it does |
|---|---|
| `humanoid_walk` | Walks a legged robot forward/back, sideways and/or turning (a turn with a distance walks an arc). |
| `humanoid_walk_to` | Walks to a point on the floor (facing the way it goes), then turns to `heading` if given. |
| `humanoid_walk_path` | Walks through points on the floor, corners rounded. |
| `humanoid_steps` | Takes the given footsteps: each is the place {x, z, heading} the robot would stand at with that foot on its home spot; feet alternate; at most a leg's length and a quarter turn apart. |
| `humanoid_stop` | Ends the walk after the step under way, feet together (queued walks are cancelled). |
| `humanoid_state` | {x, z, heading, walking, motion?, step?, steps?, legs {left, right, length, hipWidth}, gait}. |

### view

The app's 3D view: screenshots, camera, section; selection, undo, panels, video export.

| Tool | What it does |
|---|---|
| `view_screenshot` | A picture of the app's 3D view (what the user sees, without selection highlights), at most 1280 wide unless asked: use it to check what you built or moved. |
| `view_camera` | Reads the camera (target, distance, eye, direction, up in mm, projection) or sets any of it: eye + target to look from a point, or direction (from the eye towards the target), distance, projection. |
| `view_fit` | Zooms the view onto objects (with everything below them), or onto the whole scene, keeping the view direction. |
| `view_preset` | Looks from a standard direction and frames the scene: front (along -Z), back, top, bottom, right (along -X), left, home (3/4 view). |
| `view_projection` | Reads or sets the projection (the user's View › Projection choice). |
| `view_section` | Cuts the view with a plane to see inside assemblies (only the picture; nothing changes in the model). |
| `selection_get` | The object the user has selected (or null). |
| `selection_set` | Selects an object (the app shows it in the hierarchy and the properties), or clears the selection with null. |
| `edit_undo` | Undoes the last edits (the user's or yours), like Ctrl+Z. |
| `edit_redo` | Redoes undone edits, like Ctrl+Shift+Z. |
| `edit_history` | How many steps can be undone and redone, whether there are unsaved changes, and the file. |
| `app_panel` | Shows or hides the app's hierarchy, properties, automation, OPC UA client or AI agents panel; without arguments, which are open. |
| `video_export` | Renders the recorded run (from Play) to MP4 or GIF (needs ffmpeg) or a folder of PNG frames, like the timeline's Export Video. |

### io

PLC connections: Modbus TCP server, OPC UA server, OPC UA client.

| Tool | What it does |
|---|---|
| `modbus_status` | Whether the Modbus TCP server runs (port, clients, requests) and the register map: each addressed signal's table (coil, discrete input, holding or input register), address and words, plus overlapping addresses. |
| `modbus_start` | Starts (or restarts) the Modbus TCP server so a PLC can read and write signals. |
| `modbus_stop` | Stops the Modbus TCP server. |
| `modbus_assign` | Every signal without an address gets the next free one in its table. |
| `opcua_status` | Whether the OPC UA server runs: endpoint, sessions, how many nodes it publishes, inputs held from client writes. |
| `opcua_start` | Publishes every signal, actuator and status value as OPC UA variables (Input signals writable) with /Simulation Play/Pause/Reset methods, for PLCs, SCADA and HMIs. |
| `opcua_stop` | Stops the OPC UA server. |
| `opcua_nodes` | What the OPC UA server publishes for the current definitions: node id, path, type, writable, description; as CSV with csv: true (to map tags on the PLC side). |
| `opcua_client_status` | Whether the OPC UA client is connected, and to what. |
| `opcua_client_connect` | Connects MotionStudio's OPC UA client to any server: a PLC, an HMI, or MotionStudio's own (opcua_start first). |
| `opcua_client_disconnect` | Closes the client's connection. |
| `opcua_client_browse` | The children of a node (default the Objects folder): node id, name, kind (object, variable, method). |
| `opcua_client_read` | A variable's value, OPC UA type, status and whether it is writable. |
| `opcua_client_write` | Writes a variable on the connected server, converted to the node's own type. |
| `opcua_client_call` | Calls a method without arguments (MotionStudio's: object ns=1;s=/Simulation, method ns=1;s=/Simulation/Play). |

### builders

Build robots and humanoids from presets, analyse a robot's reach.

| Tool | What it does |
|---|---|
| `robot_presets` | The Robot Builder's presets: 6-axis arms, cobots, SCARAs, palletizers … {name, description, kind, axes, tool}. |
| `robot_spec_defs` | For a kind or a preset: its full spec (API units), the dimensions with symbol, meaning and range (mm), the axes with defaults (degrees, mm for sliding ones), styles, tools and colour schemes. |
| `robot_build` | Builds an industrial robot (with tool, actuators, a Home pose, gripper signals) from a preset and/or a spec, like Tools › Robot Builder. |
| `humanoid_presets` | The Humanoid Builder's presets: {name, description, base, height (mm), actuators}. |
| `humanoid_spec_defs` | The humanoid spec (of a preset or the default): dimensions (mm), the joint catalogue (key, group, what + does, defaults), bases, hands, styles, colour schemes. |
| `humanoid_build` | Builds a humanoid robot (legs that can walk, or an upper body on a pedestal; mitten, gripper or five-finger hands) from a preset and/or a spec, like Tools › Humanoid Builder. |
| `robot_analyze` | Workspace and kinematics of any robot: reach (mm from the base axis), height range, working volume (m³), base sweep, each axis's range, speed, 90° move time and DH parameters (a, alpha, d), and for the current pose its dexterity (0 = singular), manipulability and warnings (singularities, axes at limits). |

### motions

Takes and clips: record, play, import, export, train motion models.

| Tool | What it does |
|---|---|
| `take_start` | Records the robot every scan (or at `rate` per second) while the simulation runs. |
| `take_status` | {take, robot, frames, duration}. |
| `take_stop` | Ends a take and returns {rate, columns, rows, kept?} (t, the root's x y z rx ry rz, walking columns, then one per actuator). |
| `robot_play` | Plays rows like a take's: column t (s) is required; columns named after actuators set those joints; x y z rx ry rz (or x z heading) move the robot's top object. |
| `clip_add` | Keeps a motion in the project as a clip (Motions tab), from rows like a take's (t in s, then actuator names in degrees / mm, optionally x y z rx ry rz) or CSV text. |
| `clip_import` | Reads a take saved as CSV (by Record Values, a library's Recording.save, or your own program) into a clip. |
| `clip_get` | A clip or learned motion: robot, duration, columns (learned: its clips and joints); with rows: true, the data (a learned motion's clip is generated). |
| `clip_export` | Writes a clip (or a learned motion's clip) as a CSV take. |
| `clip_generate` | Makes a new clip from a learned motion: one of its clips at any length, or two blended. |
| `clip_train` | Trains a learned motion (a small neural network, like Motions › Train…) on clips of one robot: it can then play each at any length or blend two (clip_generate, Play Motion). |
