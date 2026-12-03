# MotionStudio robot API — wire protocol (version 1)

The Python, C++ and Kotlin libraries in this folder all speak this protocol. Use it directly to write a client in another language.

## Transport

- TCP. The default port is **5800** (Tools › Robot API in the app, `--port` for `motionstudio-server`).
- Each message is **one JSON object on one line** (UTF-8, ending in `\n`), in both directions.
- A request has an `id` (a number or a string), a `method`, and optional `params` (an object):

```json
{"id": 7, "method": "tool.moveL", "params": {"robot": "Robot", "target": {"z": 100}, "speed": 200}}
```

- The reply carries the same `id`, with either `result` or `error`:

```json
{"id": 7, "result": {"motion": 3, "state": "done", "progress": 1}}
{"id": 7, "error": {"code": "out_of_reach", "message": "the target is out of reach (12.0 mm off)", "motion": 3}}
```

- **Replies can come in any order.** A move with `"wait": true` (the default) is answered when the motion ends, and the server answers other requests in the meantime. Match replies to requests by `id`. A client can keep many requests open at once, for example from several threads.
- Closing the connection drops the replies it was waiting for. Its motions carry on.

## Units and frames

- Lengths are **mm**, angles are **degrees**, times are **seconds**. Speeds are per second. **Y is up.**
- A pose is `{"x", "y", "z", "rx", "ry", "rz"}`, where the rotation is Euler XYZ in degrees (the same as object transforms in MotionStudio).
- Joint values are degrees, or mm for prismatic joints. Joints are named after their actuators.
- `frame` (on Cartesian methods) can be:
  - `"base"` (the default): the robot's root object;
  - `"world"`;
  - `"tool"`: for relative moves, along and about the tool's own axes;
  - any object's name or path.

## Names

- **Robots** are named by their root object's name or its path (`"Cell/Robot"`). `scene.robots` lists them. Any object that has actuated joints below it can be used as a robot.
- **Tools** are object names or paths, looked up under the robot first. Without a `tool`, the robot's only tool is used: an object named `…TCP…`, otherwise the end of its longest chain.
- **Objects** with a name that appears more than once must be given by path, or by `#id` (the error lists both). Objects are also found by `#id` everywhere an object is named.

## Simulation

Commands that need the simulation start it when it isn't running. These are the moves (walks included), `signal.set`, `signal.waitUntil`, `sim.wait` and `actuator.run`. `timeout` and `seconds` are in **simulation** time. `sim.reset` cancels every motion, and every pending wait is answered with the error `reset`.

## Error codes

| Code | Meaning |
|---|---|
| `bad_request` | Malformed request, or a parameter of the wrong type or out of range (a robot without legs asked to walk) |
| `unknown_method` | No such method |
| `not_found` | No such robot, tool, frame, joint, pose, signal or motion |
| `ambiguous` | Several objects (or tools) match; the message lists them |
| `not_actuated` | A joint in the move has no actuator |
| `out_of_limits` | A joint target is outside the joint's range |
| `out_of_reach` | The target, or a point on the straight line, can't be reached |
| `cancelled` | The motion was stopped, or cancelled because an earlier motion on its joints failed |
| `reset` | The simulation was reset |
| `timeout` | A wait ran out (the motion or condition carries on) |
| `simulation` | The simulation can't start; the message lists the automation's errors |
| `simulation_active` | The scene can't change while the simulation is active: call `sim.reset` first |
| `unsaved` | `scene.new` / `scene.open` in the app while its project has unsaved changes: save, or pass `"discard": true` |
| `not_running` | The value exists only while the simulation runs |
| `not_available` | The method needs the MotionStudio app window (a screenshot, the camera, undo); `motionstudio-server` can't do it |
| `step_unavailable` | `scene.import` of a STEP file, but OpenCASCADE isn't installed (or is broken): install it in MotionStudio under Tools › STEP Import Support, or start `motionstudio-server --occt <dir>` |

## Motions

Every move creates a **motion** with an id.

- **Queueing.** Motions that share a joint run one after another in the order they were received. Motions that share no joint run at the same time.
- **Start-time checks.** A motion's start position, limits and reach are resolved and checked when it starts. A relative move therefore counts from where the previous one ended.
- **Failure.** When a motion fails, the queued motions that share a joint with it are cancelled.
- **Results.** A move with `"wait": false` returns `{"motion", "state", "progress"}` at once. A move with `"wait": true` returns the same object when the motion is done, or an error if it fails.
- **States:** `queued`, `running`, `done`, `failed`, `cancelled`.

## Methods

### Session and simulation

| Method | Params | Result |
|---|---|---|
| `hello` | `client?` (a name for the app's activity log) | `{server, app, version, protocol, units: {length, angle, time}}`; `app` is true in the app window, false in `motionstudio-server` |
| `app.capabilities` | — | `{version, protocol, app, step: {available, occt, message?}, physics, opcua, video, methods: [names]}` |
| `app.message` | `text` | `{shown}`: shows a short note in the app's status bar (what a program is doing) |
| `sim.state` | — | `{active, running, time, speed}` |
| `sim.play` / `sim.pause` / `sim.reset` | — | the state |
| `sim.speed` | `factor` (0.05 … 20) | the state |
| `sim.wait` | `seconds` | `{time}` once that much simulation time has passed |

### Scene and robots

| Method | Params | Result |
|---|---|---|
| `scene.robots` | — | `[{name, path, joints: [names], tools: [names], walks}]` |
| `robot.info` | `robot` | `{name, path, joints: [{name, type, unit, value, min, max \| continuous, speed, acceleration}], tools: [{name, path, joints}], poses: [names], walks}` |
| `robot.joints` | `robot` | `{jointName: value, …}` |
| `actuator.get` | `name` (any actuator in the scene) | `{name, unit, value}` (deg or mm) |
| `tool.pose` | `robot?`, `tool?`, `frame?`, `base?` | a pose |

### Moves

| Method | Params |
|---|---|
| `robot.moveJoints` | `robot?`, `joints: {name: value}`, `relative?` (false), `speed?` (% of each actuator's speed, ≤ 100), `wait?` (true) |
| `robot.moveToPose` | `robot?`, `pose` (a pose name), `speed?` (%), `wait?` |
| `robot.home` | `robot`, `speed?`, `wait?`: moves to the pose `"<robot> Home"`, else `"Home"` |
| `tool.moveL` | `robot?`, `tool?`, `base?`, `target: {x?, y?, z?, rx?, ry?, rz?}`, `frame?`, `relative?` (false), `speed?` (mm/s, default 250), `wait?` |
| `tool.moveJ` | the same as `tool.moveL`, with `speed?` in % of the joints' speed |
| `robot.stop` | `robot?` (none: every motion) → `{stopped: n}` |
| `actuator.run` | `name`, `speed` (deg/s or mm/s; 0 stops) → `{name, speed}` |

Details for the moves:

- **robot.moveJoints:** without `robot`, any actuator in the scene can be named.
- **tool.moveL target:** in an absolute move, the fields left out keep the tool's current values. If no rotation field is given, the orientation is kept. In a relative move, missing fields are 0.
- **tool.moveL base:** only the joints below that object move.
- **tool.moveL straight line:** the tool moves along a line, and its orientation turns evenly (slerp) on the way. The motion eases in and out. Rotation is timed so that 1 rad takes as long as 300 mm of travel.
- **tool.moveJ:** solves the target first (trying several start configurations if needed), then makes a synchronized joint move.
- **Fewer than six joints:** a tool with fewer than six joints above it can't hold an orientation, and giving `rx`/`ry`/`rz` is a `bad_request`.

### Walking

`walks` in `scene.robots` and `robot.info` is true for a robot that can walk: objects called `Left Foot` and `Right Foot` below its root, each moved by at least three actuated joints of its own (a humanoid the Humanoid Builder makes on legs). A walk carries the robot's root object along the floor while the legs step: each foot is set down where the plan puts it and stays there until it lifts. It is kinematic and can't fall. The floor is the root's height when the walk starts.

A place on the floor is `{x, z, heading}`: mm, and degrees about +Y (0 faces +X; positive turns to the robot's left, which is its −Z side).

| Method | Params | Result |
|---|---|---|
| `humanoid.walk` | `robot`, `forward?` (mm, negative: back), `sideways?` (mm to its left), `turn?` (degrees to its left), gait, `wait?` | a motion |
| `humanoid.walkTo` | `robot`, `x`, `z` (mm), `heading?` (degrees), `frame?`, gait, `wait?` | a motion |
| `humanoid.walkPath` | `robot`, `points: [{x, z} \| [x, z], …]` (mm), `heading?`, `frame?`, gait, `wait?` | a motion |
| `humanoid.steps` | `robot`, `steps: [{x, z, heading} \| [x, z, heading], …]` (mm, degrees), `first?` (`"left"` / `"right"`), `frame?`, gait, `wait?` | a motion |
| `humanoid.stop` | `robot` | `{stopping: n}`: walks that end after the step under way, feet together (queued walks are cancelled) |
| `humanoid.state` | `robot` | `{x, z, heading, walking, motion?, step?, steps?, legs: {left, right, length, hipWidth}, gait: {…}}` |

Details:

- **walk:** a turn given with a distance is spread over the walk, so the robot walks an arc. All zero: done at once.
- **walkTo / walkPath:** the robot faces the way it goes; corners are rounded so it turns while it walks; a point behind it makes it turn on the spot first. With `heading`, it turns on the spot at the end to face that way.
- **steps:** footsteps, one step each: a footstep is the place (x, z, heading) the robot would stand at with that foot on its home spot, so walking ahead by steps of 200 mm is `[[200, 0, 0], [400, 0, 0], …]`. The feet alternate, the first towards the turn unless `first` says; after the last footstep the other foot comes alongside, so the robot ends standing at the last place. Each footstep is at most a leg's length and a quarter turn from the one before (else `bad_request`). It is what the walk planner makes of `walkTo` and `walkPath`, and what a program that decides its own steps (a learned policy) sends.
- **frame:** `"world"` (the default); `"robot"`: the robot's place when the walk starts (x ahead, z to its right; so queued walks chain); or any object's name or path: points are on the floor below that object, turned with it, and `heading` is relative to its heading.
- **gait** (all optional, flat in `params`): `stepLength`, `sideStep`, `stepHeight`, `crouch`, `sway` (mm), `turnPerStep`, `armSwing` (degrees; 0 keeps the arms still), `stepTime` (s), `speed` (mm/s, sets the step time from the step length), `leftFoot` / `rightFoot` (object names, for a model whose feet are named differently). What is left out comes from the legs' size; `humanoid.state` returns the values.
- **Queueing:** a walk moves the leg joints (and the shoulder pitch joints while the arms swing), so walks of one robot queue one after another, and a joint move of a leg waits for the walk.
- **Errors:** a robot without legs, or a gait the legs can't do (steps too long, too fast), is a `bad_request` before anything moves. A foot that can't reach its spot on the way fails the walk with `out_of_reach`.
- `robot.stop` and `motion.cancel` stop a walk at once, mid-step; `humanoid.stop` finishes the step first.
- `humanoid.state` works while the simulation is stopped (`walking` is false then). `step` (1-based) and `steps` describe the walk under way; `motion` is absent for a sequence's Walk operation.

### Takes: recording and playing motion

| Method | Params | Result |
|---|---|---|
| `take.start` | `robot`, `rate?` (samples per second; 0 or absent: every scan) | `{take, robot, columns}` |
| `take.status` | `take` | `{take, robot, frames, duration}` |
| `take.stop` | `take`, `keep?` (keep it as a clip with this name), `replace?` | `{take, robot, rate, columns, rows, kept?}` |
| `robot.play` | `robot`, `columns`, `rows`, `relative?`, `speed?`, `place?`, `wait?` | a motion (see Motions) |

Details:

- **A take** samples the robot after every scan while the simulation runs (a stopped simulation adds nothing). Its rows hold one number per column, in API units (mm, degrees, seconds, rounded to 0.001):
  - `t`: seconds since the first sample;
  - `x`, `y`, `z`, `rx`, `ry`, `rz`: the robot's top object in the world;
  - for a robot with legs: `heading`, `walking` (1 while it walks), `step` (the step under way, from 0; -1 while it crouches, stands up or stands), `swing` (the foot in the air: 0 left, 1 right, -1 none), `progress` (0–1 through the step), `step_x`, `step_z`, `step_heading` (where the step under way puts its foot: the place the robot would stand at with that foot on its home spot, as in `humanoid.steps`; the goal between steps), `goal_x`, `goal_z`, `goal_heading` (where the walk under way ends; its own place when standing);
  - then one column per joint, named after its actuator.
- A take belongs to the connection that started it, and is dropped when that connection closes.
- **robot.play** plays rows like a take's: `t` (s, increasing) is required. Columns named after the robot's actuators set those joints; other columns are ignored. With `x y z rx ry rz` it also moves the robot's top object to that frame; with `x`, `z`, `heading` (and no `rx ry rz`) it moves it on the floor, keeping its tilt, and its height unless there is a `y` column. `place: false` plays the joints only. Between rows it interpolates. Joint values beyond a joint's range are clamped.
- **relative:** the place columns start where the robot stands now (its x, z and heading on the floor), so a recorded walk can be repeated from anywhere.
- **speed:** × the recorded pace (default 1).
- A play moves its joints and, when it moves the top object, the legs, so it queues behind walks of the same robot (and they behind it).

### Motions

| Method | Params | Result |
|---|---|---|
| `motion.status` | `motion` | `{motion, state, progress, code?, error?}` |
| `motion.wait` | `motion`, `timeout?` | the status once it is done; an error if it failed, was cancelled or timed out |
| `motion.cancel` | `motion` | the status (the joints brake and hold) |

### Robot and humanoid builders, analysis

| Method | Params | Result |
|---|---|---|
| `robot.presets` | — | `[{name, description, kind, axes, tool}]` |
| `robot.specDefs` | `kind?` (`articulated`, `scara`, `palletizer`) or `preset?` | `{kind, spec, dimensions, axes, styles, tools, schemes, kinds}` |
| `robot.build` | `preset?`, `spec?`, `name?`, `parent?`, `position?`, `frame?` | `{object, robot, actuators, tools, signals, poses, sequences, spec}` |
| `humanoid.presets` | — | `[{name, description, base, height, actuators}]` |
| `humanoid.specDefs` | `preset?`, `base?` | `{spec, dimensions, joints, bases, hands, styles, schemes}` |
| `humanoid.build` | `preset?`, `spec?`, `name?`, `height?` (mm), `demo?` (default false), `parent?`, `position?`, `frame?` | as `robot.build` |
| `robot.analyze` | `robot`, `tool?`, `samples?` (500 … 100000, default 8000) | `{robot, tool, axes, samples, reach, height, volume, sweep, base, now}` |

- **A spec** is what the Robot Builder or Humanoid Builder dialog sets. `spec` is laid over the preset (or the default), so give only what changes. Unknown keys and values out of range are errors.
  - **Robots:** `kind`, `name`, `prefix` (actuators are `<prefix>1…N`), `dims` (`{key or symbol: mm}`, see `dimensions`), `axes` (by index: `{min, max, speed, accel, home}` in degrees, or mm for sliding axes), `style`, `tool` (a key from `tools`), `scheme` (index or name), `linkScale`, `toolScale` (0.3 … 3). A SCARA's J3 range is its stroke `S`.
  - **Humanoids:** `name`, `base` (`legs`, `pedestal`), `hand` (`mitten`, `gripper`, `fingers`), `style`, `scheme`, `bulk` (0.5 … 2), `demo`, `dims` (mm), `joints` (`{key: {enabled, min, max, home, speed, accel}}`, degrees; keys from `joints`, sided ones apply to both sides). `height` scales the whole body.
- A built machine stands at the parent's origin (or `position`). The reply names its actuators (renamed when taken), tools, and the signals, poses and sequences it added (a Home pose, gripper signals, with `demo` the humanoid's poses and looping demo sequence).
- **robot.analyze** samples the robot's joint ranges: `reach` (mm from the base axis, min/max), `height` (mm, min/max), `volume` (m³), `sweep` (degrees the base turns), per axis its range, speed, the time for a 90° (100 mm) move and DH parameters `{a, alpha, d}` (mm, degrees), and for the current pose `now`: `tcp`, `reach`, `dexterity` (smallest / largest singular value of the Jacobian, 0 = singular), `manipulability` and warnings.

### Motion clips

Clips are recorded motions kept in the project (the Motions tab): a take's columns and rows. Learned motions are models trained on clips.

| Method | Params | Result |
|---|---|---|
| `clip.add` | `name`, `robot?`, `columns` + `rows` or `csv`, `rate?`, `replace?` | the clip `{name, kind, robot, duration, frames, columns, unknownColumns?}` |
| `clip.import` | `path` (CSV), `name?`, `robot?`, `replace?` | the clip |
| `clip.get` | `name`, `rows?`, and for a learned motion `clip?`, `blendClip?`, `blend?`, `duration?`, `rate?` | the clip; with `rows`, its `columns` and `rows` |
| `clip.export` | `name`, `path`, and for a learned motion the same as `clip.get` | `{path, frames, duration}` |
| `clip.generate` | `model`, `clip?`, `blendClip?`, `blend?` (0 … 1), `duration?` (s), `rate?`, `name?`, `robot?` | a new recorded clip from a learned motion |
| `clip.train` | `motions` (clip names) or `robot` (all its clips), `name?`, `quality?` (`quick`, `standard`, `thorough`), `epochs?` | the learned motion `{name, kind: "learned", robot, clips, joints}`, when training is done |

- Without `robot`, a clip belongs to the robot its CSV names, else the one whose actuators fit its columns best. Columns that aren't the robot's actuators are listed in `unknownColumns`.
- `automation.list` lists clips and learned motions under `motions`; `automation.remove` removes them; the Play Motion operation plays them.
- Training runs in the background; the reply comes when it is done (seconds to minutes).

### Signals

| Method | Params | Result |
|---|---|---|
| `signal.list` | — | `[{name, kind, type, writable, value}]` |
| `signal.get` | `name` (any symbol: `Start`, `Box.count`, `J1.pos` …) | `{value}` (in the automation's units: a prismatic `.pos` is in metres; use `actuator.get` for mm) |
| `signal.set` | `name` (an Input or Internal signal), `value` (number or bool) | `{value}` (as coerced to the signal's type) |
| `signal.waitUntil` | `condition` (an expression), `timeout?` | `{time}` once it is true |

Notes:

- `signal.get` returns a signal's initial value while the simulation is stopped.
- `signal.set` is applied at the start of the next scan, one write per scan per signal.
- `signal.waitUntil` uses the same expression language as the automation, so `"PartSeen && !Robot.moving"` works.

### Reading the automation and the run

| Method | Params | Result |
|---|---|---|
| `automation.list` | `kind?` (`signals`, `sensors`, `poses`, `sequences`, `sources`, `sinks`, `motions`) | `{signals: [...], sensors: [...], …}`: every definition in full (as the `…add` methods take them), sorted by name |
| `automation.get` | `name` | one definition by name; `is` says what it is (`signal`, `sensor`, `sequence`, `pose`, `source`, `sink`, `motion`, `actuator`) |
| `expr.check` | `text`, `assignments?` (an action list `a = 1; b = c`) | `{ok, error?, identifiers}`: compiled against the scene's symbols |
| `expr.symbols` | `name?` (wildcard) | `[{name, kind, type, writable, help?}]`: every name an expression can use |
| `expr.functions` | — | `{functions, notes}` |
| `expr.eval` | `text` | `{value, time}` on the running automation (`not_running` when stopped) |
| `sim.step` | `count?` (1) | runs that many 16 ms scans, then pauses; the state |
| `sequence.status` | `name` | `{name, active, state, enabled, cycles, cycleStart, lastCycleTime, detail?, startCondition?, enableCondition?, criticalPath: [operation names], criticalBusy, operations: [{index, name, type, state, detail?, start, end, lastStart?, lastEnd?, progress?}]}` |
| `runtime.status` | — | `{active, running, time, speed, operations, warnings, held: [{part, gripper}], moving, sources: [{name, count}], sinks, sequences: [{name, state, cycles, lastCycleTime}]}` |
| `sensor.read` | `name` | `{name, type, active, object, distance? (mm), pose? (position sensors)}`: what it sees now, stopped too |
| `timeline.info` | — | `{frames, duration, frame, time, scrubbing, active}`: every scan since Play is recorded until Reset |
| `timeline.seek` | `time` or `frame`, or `live: true` | the info: shows a recorded moment in the scene (pauses) |
| `timeline.values` | `names`, `from?`, `to?`, `step?`, `maxPoints?` (500) | `{times, values: {name: [...]}}` |
| `interference.enable` | `on?` (true) | `{on}`: the collision check between moving parts, from the next Play/Step after a reset |
| `interference.events` | — | `{on, checking, pairs, events: [{a, b, start, end, ongoing}], now: [paths]}` |
| `template.list` / `component.list` | — | `[{id, name, description}]`: the starter projects and the component library |
| `help.topics` | — | `[{id, title}]` |
| `help.get` | `topic` | `{topic, markdown}` |

### The app window: view, selection, undo, panels, video

These need the MotionStudio app; `motionstudio-server` answers them with `not_available` (except `selection.*`).

| Method | Params | Result |
|---|---|---|
| `view.screenshot` | `width?`, `height?` (pixels; default the view's shape, at most 1280 wide), `fit?` (frame the whole scene), `path?`, `inline?` | `{width, height, mimeType: "image/png", data?: base64, path?}`; with `path` the PNG is saved and `data` left out unless `inline` |
| `view.camera` | any of `target`, `eye`, `direction`, `up`, `distance` (mm), `projection` | `{target, distance, eye, direction, up, projection}` |
| `view.fit` | `object?` or `objects?` (with everything below them); none: the whole scene | the camera |
| `view.preset` | `view`: `front` (along −Z), `back`, `top`, `bottom`, `right` (along −X), `left`, `home` | the camera |
| `view.projection` | `projection?`: `orthographic`, `perspective` | the camera |
| `view.section` | any of `enabled`, `axis` (`x`, `y`, `z`), `position` (mm, world), `flip` | `{enabled, axis, position, flip}` |
| `selection.get` | — | `{object}` (as `object.get`, or null) |
| `selection.set` | `object` (null: none) | `{object}` |
| `edit.undo` / `edit.redo` | `steps?` (default 1) | `{undo, redo, unsaved, file, undone / redone}` |
| `edit.history` | — | `{undo, redo, unsaved, file}` |
| `app.panel` | `panel?` (`hierarchy`, `properties`, `automation`, `opcuaClient`, `agents`), `visible?` | `{hierarchy, properties, automation, opcuaClient, agents}`: which are open |
| `video.export` | `path`, `format?` (`mp4`, `gif`, `png` = a folder of frames; default from the extension), `fps?`, `width?`, `height?` (default 1920 × 1080), `fit?` (default true), `from?`, `to?` (s) | `{path, format, frames, width, height, fps}` |

- Screenshots and videos leave out the selection, hover and gizmo. Camera changes jump without animating, so a screenshot right after shows them.
- Undo and redo take back whole edits, the user's and programs' alike, and are refused while simulating (`simulation_active`).
- `video.export` renders the recorded run (see `timeline.info`) and needs ffmpeg for MP4 and GIF; it answers when the file is written.

### External I/O: Modbus and OPC UA

| Method | Params | Result |
|---|---|---|
| `modbus.status` | — | `{running, port?, clients, requests, map, unaddressed, problems, error?}` |
| `modbus.start` | `port?` (default 5020), `any?` (all network interfaces; default localhost) | the status |
| `modbus.stop` | — | the status |
| `modbus.assign` | — | the status, with `assigned`: every signal without an address gets the next free one in its table |
| `opcua.status` | — | `{available, running, endpoint?, sessions?, nodes, namespace, heldInputs?, error?}` |
| `opcua.start` | `port?` (default 4840), `any?` | the status |
| `opcua.stop` | — | the status |
| `opcua.nodes` | `csv?` | `[{nodeId, path, type, writable, description}]`, or `{csv}` (NodeId;Path;Type;Access;Description) |
| `opcuaClient.status` | — | `{connected, url?, motionStudio?, namespace?}` |
| `opcuaClient.connect` | `url` (`opc.tcp://host:port`), `timeout?` (s, default 10) | the status |
| `opcuaClient.disconnect` | — | `{connected: false}` |
| `opcuaClient.browse` | `node?` (default `i=85`, the Objects folder) | `{node, children: [{nodeId, name, kind}]}` (`kind`: object, variable, method, other) |
| `opcuaClient.read` | `node` | `{node, name, value, type, status, writable}` |
| `opcuaClient.write` | `node`, `value` | as `read`, with `written: true` |
| `opcuaClient.call` | `object`, `method` (node ids) | `{method, called: true}` |

- **Modbus tables** follow from the signal: an Input Bool is a coil and an Input Int/Real a holding register (the PLC writes them); other Bools are discrete inputs and other numbers input registers (the PLC reads them). A Real takes two registers (float32, high word first). Give addresses with `signal.define` (`address`) or `modbus.assign`.
- **The OPC UA server** publishes every symbol (signals, `J1.pos`, `Feed.count` …) as a variable in namespace `urn:motionstudio`, node id `ns=<index>;s=<name>`; only Input signals are writable. `/Simulation` has the methods Play, Pause and Reset.
- **The OPC UA client** talks to any server: a PLC, an HMI, or this app's own. Node ids use the standard notation (`ns=4;s=MAIN.bStart`, `i=85`). A node read once stays subscribed (20 ms), so later reads answer at once. A write uses the node's own type (`Boolean`, `Int16`, `Float`, `Double`, `String` …). In the app, the servers are the ones under Tools › External I/O and Tools › OPC UA Server; starting or stopping them here doesn't change their saved settings.

### Building scenes

These methods make and change the scene: a program can import CAD, group it, put joints through it and add the physics, sensors and logic of a digital twin, then save it. In the app the changes show at once and can be undone (Ctrl+Z).

- **The simulation must be reset.** While it is active (from Play or Step until Reset), every method that changes the scene fails with `simulation_active`. Call `sim.reset` first.
- **Positions** are poses `{x, y, z, rx, ry, rz}` (mm, degrees) of an object's frame, in its parent's frame unless `frame` names another: `"world"`, or any object (its frame, without its scale). In a change, the values left out stay as they are.
- **Points and directions** (`axis`, `pivot`, `at`, `direction`, `size`) are `{x, y, z}` or `[x, y, z]`, in mm for points and sizes.
- **Automation values** (a Move's target, a belt's speed, a wait's seconds…): a number is in API units (mm, mm/s, degrees, seconds) and is converted. A string is an expression in the automation's own units, as typed in the app: metres for slides, m/s for belts, degrees for revolute joints (`"PickGap - 0.108"`, `"Run ? 0.3 : 0"`).
- **Objects** are named by name, path, or `#id`. Every reply that describes an object carries its `id`. An id stays the same through renames and moves until the scene is opened again, so the libraries keep their handles by id. Two objects with the same name and parent (a CAD file can have them) can only be told apart by id.
- **Object replies** (`object.get`, `object.add`, `object.set` …) look like this: `{id, name, path, type, parent, children: [names], position, world, size?, color, opacity, hidden, joint?, body?, belt?}`.
  - `type` is one of `frame` (an empty, unscaled frame: build on it and hang joints from it), `mesh` (CAD geometry), `box`, `cylinder`, `sphere`, `capsule` or `basket`.
  - `position` is in the parent's frame, `world` in the world.
  - `size` (mm) is given for boxes, cylinders, spheres, capsules and baskets.

#### Projects

| Method | Params | Result |
|---|---|---|
| `scene.new` | `discard?` | `{path: null}`: an empty scene |
| `scene.open` | `path`, `discard?` | `scene.info` |
| `scene.save` | `path?` (default: the file the scene came from) | `{path}` |
| `scene.info` | — | `{path, objects, top, robots, joints: [{name, actuator}], signals, sensors, sequences, poses, sources, sinks, motions}` |
| `scene.check` | — | `{ok, problems: [text]}`: what would stop Play |
| `scene.import` | `path`, `parent?`, `name?` (for the new top object), `upAxis?` (STEP: `"z"` default, `"y"`) | `{root: object, roots: [paths], objects: n, warnings}` |

- **Paths** are files on the computer that runs MotionStudio. The libraries make relative paths absolute.
- **`discard`:** in the app, `scene.new` and `scene.open` fail with `unsaved` while the open project has unsaved changes, unless `discard` is true. `motionstudio-server` has no such guard; started without a project, it serves an empty scene.
- **`scene.import`** reads:
  - STEP (`.step`, `.stp`): its structure becomes objects, multi-body parts are split into their bodies, and colours are kept. STEP has no up axis: the model is taken to be Z-up (most CAD systems) and stood upright, unless `upAxis` is `"y"`. A big file takes a while; the reply comes when it is in.
  - URDF (`.urdf`) and MJCF (`.xml`).
  - MotionStudio projects (`.mstudio`): merged in, with clashing signal, actuator and sequence names renamed.

#### Objects

| Method | Params | Result |
|---|---|---|
| `scene.objects` | `name?` (wildcard: `"legs:*"`), `under?`, `type?`, `depth?` (levels below `under` or the top) | `[{id, name, path, type, parent}]`, in tree order |
| `object.get` | `object`, `frame?` | the object, with `inFrame` (its pose in `frame`) when `frame` is given |
| `object.add` | `type?` (`"frame"`), `name?`, `parent?`, `position?`, `frame?`, `size?` (mm: `{x, y, z}` or one number; default 100), `diameter?`, `height?` (cylinders, along their own Y), `color?` (`"#rrggbb"`), `opacity?`, `hidden?` | the object |
| `object.set` | `object`, plus any of `name`, `parent` (`null`: the top), `position`, `frame`, `size`, `diameter`, `height`, `color` (`null`: the parent's), `opacity`, `hidden` | the object |
| `object.remove` | `object` | `{removed: n}` (it and everything below it) |
| `object.group` | `objects: [names]`, `name?` | the new group: a frame at the middle of their box, under their deepest common parent |
| `object.duplicate` | `object`, then as `object.set` | the copy (with its children, joints and actuators, renamed) |
| `object.bounds` | `object`, `frame?` (`"world"`), `children?` (true) | `{min, max, center, size}` (mm, axis-aligned in `frame`) |
| `object.features` | `object`, `kinds?` (`["circle", "cylinder"]`; also `"line"`, `"plane"`), `frame?`, `minRadius?`, `maxRadius?`, `children?`, `limit?` (500) | `{features: [{object, kind, origin, axis, radius?, length?}], truncated}` |

Details:

- **Moving an object** to another parent (`parent`) keeps where it is in the world. It also keeps its joint: the joint goes on moving it the same way. At the top level, though, there is nothing to move on, so the joint is removed.
- **`object.features`** finds the CAD geometry a joint's axis comes from: round edges (`circle`: centre, axis, radius), round faces (`cylinder`: the axis through the middle, radius, length), straight edges (`line`) and flat faces (`plane`: centre and normal). The Hierarchy's *Pick Axis on Model* uses the same recognition.

#### Joints and physics

| Method | Params | Result |
|---|---|---|
| `joint.add` | `name?`, `parent`, `child`, `axis`, `type?` (`"revolute"`), `pivot?`, `frame?` (`"world"`), `min?`, `max?`, `continuous?`, `value?`, `actuator?`, `follows?` | the joint |
| `joint.get` | `joint`, `frame?` | the joint: `{name, type, unit, parent, child, axis, pivot?, min, max \| continuous, value, actuator: {name, mode, speed, acceleration, enabled, target?, active?} \| null, follows?: {joint, ratio, offset}}` |
| `joint.set` | `joint`, then any of `name`, `axis`, `pivot`, `frame`, `min`, `max`, `continuous`, `value`, `actuator`, `follows` | the joint |
| `joint.remove` | `joint` | `{removed: true}`: the joint and its actuator; the part stays where it is |
| `body.set` | `object`, `mass?` (kg), `gravity?`, `collision?`, `remove?` | the object: it is a rigid body (MuJoCo physics: it falls, rides belts, can be gripped) |
| `belt.set` | `object`, `speed?` (mm/s, or an expression in m/s), `direction?` (default: its own frame, or `frame`), `enabled?`, `remove?` | the object: its top surface is a conveyor belt |

Details:

- **Joints are named** by their name, their actuator's name, or the object they move.
- **The child goes under the parent** if it isn't already there.
- **`axis` and `pivot`** are in the world unless `frame` says. The pivot defaults to the child's origin. A revolute joint needs a parent without a stretched scale: hang the parts from a `frame`, not from a sized box.
- **`min` and `max`** are in degrees, or mm for `"prismatic"` joints, which need them.
- **`value`** sets the joint where it starts.
- **Actuators.** A joint gets an actuator named after it, unless `actuator` is `false` or the joint `follows` another.
  - `actuator: {name?, speed?, acceleration?, mode?, target?, active?, enabled?}` sets its fields.
  - `speed` and `acceleration` are in deg/s and deg/s², or mm/s and mm/s². `speed` may also be an expression.
  - `mode` is `"position"` or `"speed"`. `target` and `active` bind it to expressions.
- **Couplings.** `follows: {joint, ratio?, offset?}` (or just a joint's name) couples the joint to another: value = ratio · master + offset. Gears, belts and mirrored grippers work this way.

#### Signals, sensors, poses, sequences and part flow

| Method | Params | Result |
|---|---|---|
| `signal.add` | `name`, `kind?` (`"internal"`, `"input"`, `"derived"`), `type?` (`"bool"`, `"int"`, `"real"`), `value?`, `expression?` (derived), `description?`, `address?` (Modbus) | `{name, kind, type, value}` |
| `sensor.add` | `name`, `type` (`"beam"`, `"distance"`, `"zone"`, `"position"`), `mount?`, `at?`, `direction?` (rays), `range?` (rays, mm), `size?` (zones, mm), `bounds?` (zones: the mount's box), `frame?` (default: the mount's), `detects?` (`"any"`, `"bodies"` or an object), `description?` | the sensor |
| `pose.add` | `name`, `joints?` (`{actuator: value}`), `robot?` (without `joints`: where it stands now), `replace?` | `{name, joints}` |
| `sequence.add` | `name`, `operations: [operation]`, `loop?`, `enable?`, `start?`, `replace?` | `sequence.get` |
| `sequence.get` | `name` | `{name, loop, enable?, start?, operations}` |
| `source.add` | `name`, `template` (an object), `interval?` (seconds) or `trigger?` (an expression), `enable?`, `max?`, `whenClear?` (true) | the source |
| `sink.add` | `name`, `mount?`, `at?`, `size?` or `bounds?`, `frame?`, `source?` (only its copies), `enable?` | the sink |
| `automation.remove` | `name` | `{removed: "signal" \| "sensor" \| "sequence" \| "source" \| "sink" \| "pose" \| "motion"}` |

Details:

- **Shared names.** Signals, actuators, sequences, sources and sinks share one set of names, and each name must be usable in expressions (letters, digits and `_`).
- **Sensors** move with their mount. A sensor's zone box keeps its mount's orientation, so a `size` given in another `frame` is turned into the mount's frame, which is exact for frames turned by right angles.
- **Operations** are objects with a `type` and a `name`. Each runs after the one before it, unless `after` lists others: names (the nearest earlier operation of that name) or 0-based indices. `"after": []` means it runs at the start of the cycle.
- **Every operation** can have `onStart` and `onFinish` actions (`"Count = Count + 1; Busy = true"`) and a `startCondition`.
- **Operation types and their fields:**

| `type` | Fields |
|---|---|
| `move` | `actuator`, `target`, `speed?` |
| `moveToPose` | `pose`, `speed?` (% of the actuators' speeds), `part?`, `sensor?` |
| `run` | `actuator`, `speed` |
| `stop` | `actuator` |
| `set` | (only its actions) |
| `wait` | `seconds` |
| `waitFor` | `condition` |
| `grip` | `gripper` (an object), `sensor` (what it sees is picked) or `part` |
| `release` | `gripper` |
| `moveL` | `tool`, `pose`, `speed?` (mm/s), `part?`, `sensor?` |
| `walk` | `robot`, then `forward?`, `sideways?` (mm), `turn?` (degrees), or `to` (an object), or `route` (`[[x, z], …]` mm) with `heading?`; `speed?` (mm/s) |
| `playMotion` | `motion`, `robot?`, `relative?`, `speed?` (× the recorded pace), `clip?`, `blendClip?`, `blend?`, `seconds?` |

- **`sequence.get`** returns the operations as stored. `after` is a list of indices, and values are expression strings in the automation's units (a `move` sent with `"target": 120` for a slide comes back as `"0.12"`).

#### Changing definitions in place

| Method | Params | Result |
|---|---|---|
| `signal.define` | `name`, then any of `rename`, `kind`, `type`, `value`, `expression`, `description`, `address` (null: none) | the signal (as `automation.get`) |
| `sensor.set` | `name`, then any of `rename` and `sensor.add`'s params (with `frame`, give `at`/`direction`/`size` again) | the sensor |
| `source.set` | `name`, then any of `rename`, `template`, `interval`, `trigger`, `enable`, `max`, `whenClear` | the source |
| `sink.set` | `name`, then any of `rename`, `mount`, `at`, `size`, `bounds`, `frame`, `source` (null: any part), `enable` | the sink |
| `sequence.set` | `name`, then any of `rename`, `loop`, `enable`, `start` | the sequence (operations unchanged) |
| `pose.teachOnPart` | `name`, `part`, `robot?`, `tool?`, `replace?` | the pose, with `taughtOnPart` and `tool` |
| `joints.storeInit` | `robot?` | `{initial: {actuator: value}}`: current values become the initial ones |
| `joints.toInit` | `robot?` | `{joints}`: joints back at their initial values |

A rename rewrites every expression that used the old name.

#### Assembly mates

A feature is `{object, kind, point, direction?, frame?}`: `kind` is `plane` (a point on it and its outward normal), `axis`, `circle` (a round edge's centre and axis) or `point`; points in mm, in the world unless `frame`. `object.features` finds them.

| Method | Params | Result |
|---|---|---|
| `mate.add` | `moving`, `fixed`, `type?` (`flush`, `concentric`, `insert`, `coincident`, `parallel`, `perpendicular`), `aligned?`, `offset?` (mm), `name?` | `{name, type, moving, fixed, aligned, offset, enabled, satisfied, description, problems?}` |
| `mate.list` | — | `[mate]` |
| `mate.set` | `mate`, then any of `type`, `aligned`, `offset`, `enabled`, `rename` | the mate |
| `mate.remove` | `mate` | `{removed: true}` |
| `assembly.solve` | — | `{ok, moved, problems, iterations}` |

#### Looking, measuring, exporting

| Method | Params | Result |
|---|---|---|
| `scene.raycast` | `from`, `direction`, `frame?`, `range?` (mm), `ignore?` (an object and what is below it) | `{hit, object?, id?, distance?, point?}` |
| `measure.distance` | `a`, `b`: objects or points `{x, y, z}` (mm, world) | `{distance, delta, boxGap?, boxesOverlap?}` |
| `object.showAll` | `under?` | `{shown: n}` |
| `scene.export` | `path`, `format?` (`urdf`, `mjcf`; default from the extension) | `{path, format, meshFiles, warnings}` |
| `template.open` | `template` (id or name), `discard?` | `scene.info` with `template` |
| `component.insert` | `component` (id or name), `parent?`, `position?`, `frame?` | the component's top object |

## Example session

```
→ {"id":1,"method":"hello","params":{"client":"netcat"}}
← {"id":1,"result":{"protocol":1,"server":"MotionStudio","units":{"angle":"deg","length":"mm","time":"s"},"version":"0.1.0"}}
→ {"id":2,"method":"tool.pose","params":{"robot":"Robot"}}
← {"id":2,"result":{"rx":0,"ry":0,"rz":0,"x":570,"y":715,"z":0}}
→ {"id":3,"method":"tool.moveL","params":{"robot":"Robot","target":{"y":-50},"relative":true,"wait":false}}
← {"id":3,"result":{"motion":1,"progress":0,"state":"queued"}}
→ {"id":4,"method":"motion.wait","params":{"motion":1}}
← {"id":4,"result":{"motion":1,"progress":1,"state":"done"}}
```
