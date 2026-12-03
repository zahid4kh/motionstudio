// The tools that map onto robot API methods (api/PROTOCOL.md), by toolset.
// Arguments are the method's params; descriptions say what the agent needs:
// units, frames, what to call before and after.
#include "Tools.h"
#include "McpServer.h"
#include <QJsonArray>
#include <QJsonDocument>

namespace mcp {

using namespace schema;

namespace {

// Common arguments
const QJsonObject kRobot = str("The robot: its root object's name or path (scene_robots lists them). Give it (or a tool): it isn't guessed.");
const QJsonObject kTool = str("The tool (object name or path, looked up under the robot first). Default: the robot's only tool.");
const QJsonObject kFrame = str("The frame the target is in: \"base\" (the robot's root, default), \"world\", \"tool\" (relative moves along the tool's own axes), or any object's name/path. Y is up.");
const QJsonObject kPoseFrame = str("The frame to report the pose in: \"base\" (the robot's root, default), \"world\", or any object's name/path. Y is up.");
const QJsonObject kWait = boolean("Wait until the motion ends (default true; the answer comes when it is done, or after the wait limit with the motion id).");
const QJsonObject kObject = str("The object: name, path (\"Cell/Robot\") or \"#id\".");
const QJsonObject kPlaceFrame = str("Where coordinates are given: \"world\", or an object (its frame, without scale). Default: the parent's frame.");
const QJsonObject kExpr = str("An expression in the automation's language and units (metres for slides, degrees for revolute joints, m/s for belts).");

QJsonObject gaitProps() {
    return QJsonObject{
        {"stepLength", num("mm")}, {"sideStep", num("mm")}, {"stepHeight", num("mm")}, {"crouch", num("mm")},
        {"sway", num("mm")}, {"turnPerStep", num("degrees")}, {"armSwing", num("degrees (0 keeps the arms still)")},
        {"stepTime", num("seconds")}, {"speed", num("mm/s (sets the step time from the step length)")},
        {"leftFoot", str("object name of the left foot, if not \"Left Foot\"")},
        {"rightFoot", str("object name of the right foot, if not \"Right Foot\"")}};
}

T withGait(T t) {
    const QJsonObject g = gaitProps();
    for (auto it = g.begin(); it != g.end(); ++it) t.arg(it.key(), it.value().toObject());
    return t;
}

std::vector<Tool> projectTools() {
    return {
        T("app_capabilities", "app.capabilities").set("project").readOnly()
            .title("What MotionStudio can do")
            .desc("Version, whether this is the app window or the headless engine, and which optional parts work: "
                  "STEP import (OpenCASCADE), physics (MuJoCo), OPC UA, video export, plus every API method."),
        T("app_message", "app.message").set("project").idempotent()
            .title("Show a note in the app")
            .desc("Shows a short note in the MotionStudio status bar, so the user sees what you are doing (\"Adding the conveyor\").")
            .arg("text", str("At most 200 characters."), true),
        T("scene_info", "scene.info").set("project").readOnly()
            .title("Summary of the open scene")
            .desc("The project file, the number of objects, the top-level objects, robots, joints with their actuators, "
                  "and the names of signals, sensors, sequences, poses, sources, sinks and motions. Start here."),
        T("scene_check", "scene.check").set("project").readOnly()
            .title("Check the automation")
            .desc("Validates the scene's automation: {ok, problems}. Every problem would stop sim_play. Call it after edits."),
        T("scene_new", "scene.new").set("project").destructive()
            .title("Start an empty scene")
            .desc("Replaces the open scene with an empty one. In the app, fails with \"unsaved\" if the project has unsaved changes "
                  "unless discard is true: ask the user before discarding their work.")
            .arg("discard", boolean("Throw away unsaved changes (ask the user first).")),
        T("scene_open", "scene.open").set("project").destructive()
            .title("Open a project")
            .desc("Opens a .mstudio project (a path on the computer running MotionStudio) and returns scene_info. "
                  "Fails with \"unsaved\" if the open project has unsaved changes, unless discard is true.")
            .arg("path", str("Absolute path of the .mstudio file."), true)
            .arg("discard", boolean("Throw away unsaved changes (ask the user first).")),
        T("scene_save", "scene.save").set("project").idempotent()
            .title("Save the project")
            .desc("Saves the scene as a .mstudio project. Without a path it saves to the file it came from.")
            .arg("path", str("Absolute path to save to (.mstudio). Default: the current file.")),
        T("scene_import", "scene.import").set("project").timeout(900)
            .title("Import CAD or a robot model")
            .desc("Imports a file into the scene: STEP (.step/.stp; its assembly becomes objects, multi-body parts are split, "
                  "colours kept; taken as Z-up and stood upright unless upAxis is \"y\"), URDF (.urdf), MJCF (.xml), or another "
                  "MotionStudio project (.mstudio, merged in). Big STEP files take a while. Returns the new top object.")
            .arg("path", str("Absolute path of the file."), true)
            .arg("parent", str("Object to put it under (default: the top level)."))
            .arg("name", str("Name for the new top object."))
            .arg("upAxis", str("STEP only: the model's up axis (default \"z\", most CAD systems).", {"z", "y"})),
    };
}

std::vector<Tool> objectTools() {
    const QJsonObject size = any("Size in mm: {x, y, z}, or one number for all three.");
    auto objectArgs = [&](T t, bool creating) {
        t.arg("name", str(creating ? "Name (default: from the type)." : "New name."))
         .arg("parent", creating ? str("Parent object (default: the top level).")
                                 : any("New parent (name, path or #id), or null for the top level. The object keeps its place in the world."))
         .arg("position", pose("Pose of the object's frame in its parent's frame (or `frame`). Values left out stay as they are."))
         .arg("frame", kPlaceFrame)
         .arg("size", size)
         .arg("diameter", num("Cylinders, spheres, capsules: diameter in mm."))
         .arg("height", num("Cylinders, capsules: height in mm (along their own Y)."))
         .arg("color", creating ? str("\"#rrggbb\".") : any("\"#rrggbb\", or null to use the parent's colour."))
         .arg("opacity", num("0 (invisible) … 1 (solid)."))
         .arg("hidden", boolean("Hide it (and everything below it)."));
        return t;
    };
    return {
        T("scene_objects", "scene.objects").set("objects").readOnly()
            .title("List objects")
            .desc("Objects in tree order: [{id, name, path, type, parent}]. Filter by name (wildcards: \"legs:*\"), by subtree "
                  "(`under`), by type and by depth. A big CAD import has thousands: filter, or use depth 1 first.")
            .arg("name", str("Name pattern with * and ? wildcards."))
            .arg("under", str("Only objects below this one."))
            .arg("type", str("Only this type.", {"frame", "mesh", "box", "cylinder", "sphere", "capsule", "basket"}))
            .arg("depth", integer("Levels below `under` (or the top) to list; 1 = direct children.")),
        T("object_get", "object.get").set("objects").readOnly()
            .title("Describe an object")
            .desc("{id, name, path, type, parent, children, position (in the parent), world, size, color, opacity, hidden, "
                  "joint?, body?, belt?}. With `frame`, also `inFrame`: its pose in that frame.")
            .arg("object", kObject, true)
            .arg("frame", str("Also give its pose in this frame (\"world\" or an object).")),
        objectArgs(T("object_add", "object.add").set("objects")
            .title("Add an object")
            .desc("Adds a frame (an empty, unscaled frame to build on and hang joints from), box, cylinder, sphere, capsule "
                  "or basket. Returns the object with its id.")
            .arg("type", str("Default \"frame\".", {"frame", "box", "cylinder", "sphere", "capsule", "basket"})), true),
        objectArgs(T("object_set", "object.set").set("objects").idempotent()
            .title("Change an object")
            .desc("Renames, moves, re-parents (keeping its place in the world and its joint), resizes, recolours, fades or hides an object. "
                  "Only the arguments given change.")
            .arg("object", kObject, true), false),
        T("object_remove", "object.remove").set("objects").destructive()
            .title("Remove an object")
            .desc("Removes the object and everything below it (with their joints). Returns {removed: n}. Undo in the app with edit_undo.")
            .arg("object", kObject, true),
        T("object_group", "object.group").set("objects")
            .title("Group objects")
            .desc("Puts objects under a new frame at the middle of their box, under their deepest common parent. Returns the group.")
            .arg("objects", array("Objects to group (names, paths or #ids).", str("")), true)
            .arg("name", str("Name of the group.")),
        objectArgs(T("object_duplicate", "object.duplicate").set("objects")
            .title("Duplicate an object")
            .desc("Copies an object with its children, joints and actuators (renamed so names stay unique), then applies the "
                  "changes given (like object_set). Returns the copy.")
            .arg("object", kObject, true), false),
        T("object_bounds", "object.bounds").set("objects").readOnly()
            .title("Bounding box")
            .desc("{min, max, center, size} in mm, axis-aligned in `frame` (default world), including children unless children is false.")
            .arg("object", kObject, true)
            .arg("frame", str("\"world\" (default) or an object."))
            .arg("children", boolean("Include everything below it (default true).")),
        T("object_features", "object.features").set("objects").readOnly()
            .title("Find CAD features")
            .desc("Recognised geometry on a CAD part, to place joints and sensors: round edges (circle: centre, axis, radius), "
                  "round faces (cylinder: axis through the middle, radius, length), straight edges (line) and flat faces (plane: "
                  "centre and normal). Coordinates in `frame` (default world), mm.")
            .arg("object", kObject, true)
            .arg("kinds", array("Default [\"circle\", \"cylinder\"].", str("", {"circle", "cylinder", "line", "plane"})))
            .arg("frame", str("\"world\" (default) or an object."))
            .arg("minRadius", num("mm")).arg("maxRadius", num("mm"))
            .arg("children", boolean("Look in its children too."))
            .arg("limit", integer("At most this many (default 500)."))
    };
}

std::vector<Tool> mechanicsTools() {
    const QJsonObject actuator = any(
        "The joint's actuator: false for none, or {name?, speed? (deg/s or mm/s, or an expression), acceleration?, "
        "mode? (\"position\" | \"speed\"), target? (expression binding), active? (expression), enabled?}. "
        "Default: an actuator named after the joint (none when it follows another joint).");
    const QJsonObject follows = any("Couple this joint to another: {joint, ratio?, offset?} or just the joint's name. Value = ratio · master + offset (gears, belts, mirrored jaws).");
    auto jointArgs = [&](T t, bool creating) {
        t.arg("axis", vec3("Axis direction, in `frame` (default world)."), creating)
         .arg("pivot", vec3("A point on the axis in mm, in `frame` (default: the child's origin)."))
         .arg("frame", str("\"world\" (default) or an object, for axis and pivot."))
         .arg("min", num("Lower limit: degrees, or mm for prismatic joints (which need limits)."))
         .arg("max", num("Upper limit: degrees or mm."))
         .arg("continuous", boolean("Revolute without limits (wheels, turntables)."))
         .arg("value", num("Where the joint starts: degrees or mm."))
         .arg("actuator", actuator)
         .arg("follows", follows)
         .arg("name", str("Joint name."));
        return t;
    };
    return {
        jointArgs(T("joint_add", "joint.add").set("mechanics")
            .title("Add a joint")
            .desc("Makes `child` move relative to `parent` about (revolute) or along (prismatic) an axis. The child goes under "
                  "the parent. A revolute joint needs a parent without stretched scale: hang parts from a frame, not a sized box. "
                  "Returns the joint (joint_get's shape).")
            .arg("parent", str("The part that holds it."), true)
            .arg("child", str("The part that moves."), true)
            .arg("type", str("Default \"revolute\".", {"revolute", "prismatic"})), true),
        T("joint_get", "joint.get").set("mechanics").readOnly()
            .title("Describe a joint")
            .desc("{name, type, unit, parent, child, axis, pivot, min, max | continuous, value, actuator {name, mode, speed, "
                  "acceleration, enabled, target?, active?} | null, follows?}. Joints are named by their name, their actuator's "
                  "name or the object they move.")
            .arg("joint", str("Joint name, actuator name or moved object."), true)
            .arg("frame", str("Frame for axis and pivot: \"world\" (default) or an object.")),
        jointArgs(T("joint_set", "joint.set").set("mechanics").idempotent()
            .title("Change a joint")
            .desc("Changes a joint's axis, pivot, limits, start value, actuator or coupling. Only the arguments given change.")
            .arg("joint", str("Joint name, actuator name or moved object."), true), false),
        T("joint_remove", "joint.remove").set("mechanics").destructive()
            .title("Remove a joint")
            .desc("Removes a joint and its actuator; the part stays where it is.")
            .arg("joint", str("Joint name, actuator name or moved object."), true),
        T("body_set", "body.set").set("mechanics").idempotent()
            .title("Make a rigid body")
            .desc("Gives an object MuJoCo physics: it falls, collides, rides belts and can be gripped. remove: true takes it away.")
            .arg("object", kObject, true)
            .arg("mass", num("kg"))
            .arg("gravity", boolean("Affected by gravity (default true)."))
            .arg("collision", boolean("Collides (default true)."))
            .arg("remove", boolean("Make it a plain object again.")),
        T("belt_set", "belt.set").set("mechanics").idempotent()
            .title("Make a conveyor belt")
            .desc("Makes an object's top surface a conveyor belt that carries rigid bodies.")
            .arg("object", kObject, true)
            .arg("speed", numOrExpr("mm/s, or an expression in m/s (\"Run ? 0.3 : 0\")."))
            .arg("direction", vec3("Direction of travel (default: the object's own X, or in `frame`)."))
            .arg("frame", str("Frame of `direction`."))
            .arg("enabled", boolean("On (default true)."))
            .arg("remove", boolean("Make it a plain object again.")),
    };
}

std::vector<Tool> automationTools() {
    const QJsonObject operation = object(
        "An operation: {type, name, …}. Types and fields: move {actuator, target, speed?}; moveToPose {pose, speed? (%), part?, sensor?}; "
        "run {actuator, speed}; stop {actuator}; set (actions only); wait {seconds}; waitFor {condition}; grip {gripper, sensor | part}; "
        "release {gripper}; moveL {tool, pose, speed? (mm/s), part?, sensor?}; walk {robot, forward?/sideways? (mm), turn? (deg) | to (object) | "
        "route [[x, z], …] with heading?; speed?}; playMotion {motion, robot?, relative?, speed?, clip?, blendClip?, blend?, seconds?}. "
        "Every operation may have after (names or 0-based indices; [] = at the start of the cycle; default: the one before), "
        "onStart / onFinish actions (\"Count = Count + 1; Busy = true\") and startCondition. Numbers are API units (mm, mm/s, "
        "degrees, s); strings are expressions in automation units.",
        {{"type", str("", {"move", "moveToPose", "run", "stop", "set", "wait", "waitFor", "grip", "release", "moveL", "walk", "playMotion"})},
         {"name", str("")}},
        {"type"});
    return {
        T("signal_list", "signal.list").set("automation").readOnly()
            .title("List signals")
            .desc("Every signal: [{name, kind (input/internal/derived/sensor), type (bool/int/real), writable, value}]."),
        T("signal_get", "signal.get").set("automation").readOnly()
            .title("Read a value")
            .desc("Any symbol's value: a signal (Start), an actuator's status (J1.pos, J1.moving), a sequence's (Cell.running), "
                  "a source's count (Feeder.count). Automation units (a slide's .pos is metres; actuator_get gives mm). "
                  "While stopped: the initial value.")
            .arg("name", str("The symbol."), true),
        T("signal_set", "signal.set").set("automation")
            .title("Write a signal")
            .desc("Writes an Input or Internal signal (applied at the next scan; starts the simulation if needed), like a PLC or "
                  "an operator would. Returns the value as stored.")
            .arg("name", str("An Input or Internal signal."), true)
            .arg("value", any("A number or true/false."), true),
        T("signal_wait_until", "signal.waitUntil").set("automation").timeout(600)
            .title("Wait for a condition")
            .desc("Runs the simulation until an expression is true (\"PartSeen && !Robot.moving\"); returns {time}. timeout in "
                  "simulation seconds.")
            .arg("condition", kExpr, true)
            .arg("timeout", num("Simulation seconds.")),
        T("signal_add", "signal.add").set("automation")
            .title("Add a signal")
            .desc("Adds a signal: input (written from outside: PLC, operator, signal_set), internal (written by actions), or "
                  "derived (an expression of others). Names must be usable in expressions (letters, digits, _).")
            .arg("name", str("Signal name (letters, digits, _), unique among signals, actuators, sequences, sources and sinks."), true)
            .arg("kind", str("Default \"internal\".", {"internal", "input", "derived"}))
            .arg("type", str("Default \"bool\".", {"bool", "int", "real"}))
            .arg("value", any("Initial value."))
            .arg("expression", kExpr)
            .arg("description", str("What it means, for people."))
            .arg("address", integer("Modbus address.")),
        T("sensor_add", "sensor.add").set("automation")
            .title("Add a sensor")
            .desc("Adds a sensor with its signal: beam (a light barrier: true while the ray is blocked), distance (a laser: "
                  "the distance in m, a real), zone (true while something is in a box), position (where the detected part is: "
                  ".x .y .z .rx .ry .rz slots). It moves with its mount.")
            .arg("name", str("Sensor (and signal) name."), true)
            .arg("type", str("", {"beam", "distance", "zone", "position"}), true)
            .arg("mount", str("The object it is fixed to."))
            .arg("at", vec3("Ray origin or zone centre (mm, in `frame`)."))
            .arg("direction", vec3("Ray direction (beam, distance)."))
            .arg("range", num("Ray length, mm."))
            .arg("size", vec3("Zone size, mm."))
            .arg("bounds", str("Zone: use this object's box instead of at/size."))
            .arg("frame", str("Frame of at/direction/size (default: the mount's)."))
            .arg("detects", str("\"any\", \"bodies\" (rigid bodies only) or an object."))
            .arg("description", str("What it means, for people.")),
        T("pose_add", "pose.add").set("automation")
            .title("Teach a pose")
            .desc("Stores a named set of joint values (for moveToPose operations and robot_move_to_pose). Without joints, takes "
                  "the robot's current values.")
            .arg("name", str("Pose name."), true)
            .arg("joints", map("{actuator: value} in degrees or mm.", num("")))
            .arg("robot", kRobot)
            .arg("replace", boolean("Overwrite a pose with this name.")),
        T("sequence_add", "sequence.add").set("automation")
            .title("Add a sequence")
            .desc("Adds the logic that runs on Play: a list of operations, each after the one before unless `after` says. "
                  "Returns the stored sequence.")
            .arg("name", str("Sequence name (usable in expressions: Name.running …)."), true)
            .arg("operations", array("The operations, in order.", operation), true)
            .arg("loop", boolean("Start again when a cycle ends."))
            .arg("enable", kExpr)
            .arg("start", str("Expression that starts a cycle (a rising edge)."))
            .arg("replace", boolean("Overwrite a sequence with this name.")),
        T("sequence_get", "sequence.get").set("automation").readOnly()
            .title("Read a sequence")
            .desc("{name, loop, enable?, start?, operations} as stored: after as indices, values as expressions in automation units.")
            .arg("name", str("Sequence name."), true),
        T("source_add", "source.add").set("automation")
            .title("Add a part source")
            .desc("Makes copies of a template object while simulating: every `interval` seconds or on a rising `trigger`. The "
                  "template is hidden while running; copies are rigid bodies if it is one.")
            .arg("name", str("Source name (Name.count counts its copies)."), true)
            .arg("template", str("The object to copy."), true)
            .arg("interval", num("Seconds between copies."))
            .arg("trigger", kExpr)
            .arg("enable", kExpr)
            .arg("max", integer("At most this many copies."))
            .arg("whenClear", boolean("Wait until the spot is clear (default true).")),
        T("sink_add", "sink.add").set("automation")
            .title("Add a part sink")
            .desc("A zone that takes parts away (copies and top-level rigid bodies that enter it).")
            .arg("name", str("Sink name (Name.count counts what it took)."), true)
            .arg("mount", str("The object it is fixed to."))
            .arg("at", vec3("Centre, mm.")).arg("size", vec3("Size, mm."))
            .arg("bounds", str("Use this object's box."))
            .arg("frame", str("Frame of at/size."))
            .arg("source", str("Only take this source's copies."))
            .arg("enable", kExpr),
        T("automation_remove", "automation.remove").set("automation").destructive()
            .title("Remove automation")
            .desc("Removes a signal, sensor, sequence, source, sink, pose or motion by name. Returns what it was.")
            .arg("name", str("Name of the signal, sensor, sequence, source, sink, pose or motion."), true),
    };
}

std::vector<Tool> readTools() {
    return {
        T("automation_list", "automation.list").set("automation").readOnly()
            .title("Every automation definition")
            .desc("The full definitions of signals (kind, type, initial value, expression, Modbus address), sensors (type, mount, "
                  "ray or zone, what they detect, problems), poses (joint values, taught on a part), sequences (every operation), "
                  "part sources and sinks, and motions. Filter with kind.")
            .arg("kind", str("Only one kind.", {"signals", "sensors", "poses", "sequences", "sources", "sinks", "motions"})),
        T("automation_get", "automation.get").set("automation").readOnly()
            .title("One automation definition")
            .desc("The definition of a signal, sensor, sequence, pose, source, sink, motion or actuator by name; `is` says which.")
            .arg("name", str("Its name."), true),
        T("expr_check", "expr.check").set("automation").readOnly()
            .title("Check an expression")
            .desc("Compiles an expression (or, with assignments: true, an action list like \"Count = Count + 1; Busy = true\") "
                  "against the scene's symbols, before you put it in a sequence, binding or derived signal: {ok, error?, identifiers}.")
            .arg("text", str("The expression or actions."), true)
            .arg("assignments", boolean("It is an action list (name = expression; …), as in onStart/onFinish.")),
        T("expr_symbols", "expr.symbols").set("automation").readOnly()
            .title("Symbols for expressions")
            .desc("Every name an expression can use: signals, actuator slots (J1.pos, J1.moving, J1.target …), sequence slots "
                  "(Cell.running, Cell.cycles …), source and sink counts, sensor position slots, with kind, type, writable and help. "
                  "Filter with a wildcard name (\"J1.*\").")
            .arg("name", str("Wildcard filter, e.g. \"*.pos\".")),
        T("expr_functions", "expr.functions").set("automation").readOnly()
            .title("Expression functions")
            .desc("The functions and operators the expression language has (trig in degrees, rising/falling edges …)."),
        T("expr_eval", "expr.eval").set("automation").readOnly()
            .title("Evaluate an expression now")
            .desc("Evaluates an expression on the running automation (after sim_play or sim_step): {value, time}.")
            .arg("text", kExpr, true),
        T("sequence_status", "sequence.status").set("simulation").readOnly()
            .title("Sequence status")
            .desc("A sequence's live state while simulating: state, cycles, last cycle time (s), the critical path of the last "
                  "cycle (the operations that set its length) and each operation's state (waiting/running/done), why it waits "
                  "(detail), start/end times and progress. Use it to see where a cycle is stuck or what to speed up.")
            .arg("name", str("Sequence name."), true),
        T("runtime_status", "runtime.status").set("simulation").readOnly()
            .title("What is happening now")
            .desc("While simulating: the operations running now, runtime warnings (unreachable targets …), parts held by grippers, "
                  "actuators moving, source and sink counts, and every sequence's state, cycles and last cycle time."),
        T("sensor_read", "sensor.read").set("simulation").readOnly()
            .title("Read a sensor")
            .desc("What a sensor sees in the scene right now (also while stopped): active, the object it detects, the distance "
                  "(mm, ray sensors) and the part's pose (position sensors, mm/degrees in the sensor's frame).")
            .arg("name", str("Sensor name."), true),
        T("sim_step", "sim.step").set("simulation")
            .title("Step the simulation")
            .desc("Runs exactly `count` scans (16 ms each) and pauses: to watch logic step by step. Starts the simulation if needed.")
            .arg("count", integer("Scans to run (default 1, at most 10000).")),
        T("timeline_info", "timeline.info").set("simulation").readOnly()
            .title("Recording")
            .desc("Every scan since Play is recorded until Reset: {frames, duration (s), frame and time on display, scrubbing}."),
        T("timeline_seek", "timeline.seek").set("simulation")
            .title("Scrub the recording")
            .desc("Shows a recorded moment in the scene (pauses the simulation): by time (s) or frame; live: true goes back to "
                  "the latest scan.")
            .arg("time", num("Seconds since Play.")).arg("frame", integer("Frame number."))
            .arg("live", boolean("Back to the latest scan.")),
        T("timeline_values", "timeline.values").set("simulation").readOnly()
            .title("Signal history")
            .desc("The recorded values of symbols over time (a signal trace): {times, values: {name: [..]}}. Sampled evenly to "
                  "maxPoints, or every `step` seconds.")
            .arg("names", array("Symbols: signals, J1.pos, Cell.running …", str("A symbol name.")), true)
            .arg("from", num("Start, s.")).arg("to", num("End, s."))
            .arg("step", num("Seconds between samples."))
            .arg("maxPoints", integer("At most this many samples (default 500).")),
        T("interference_enable", "interference.enable").set("simulation").idempotent()
            .title("Collision check")
            .desc("Turns the interference check between moving parts on or off (it starts with the next Play/Step from reset). "
                  "Parts already touching at the start are taken as assembled that way.")
            .arg("on", boolean("On (default true).")),
        T("interference_events", "interference.events").set("simulation").readOnly()
            .title("Collisions found")
            .desc("Collisions the check found: pairs of objects with start/end times, and which collide now."),
        T("template_list", "template.list").set("project").readOnly()
            .title("Starter projects")
            .desc("The templates MotionStudio ships with (working automation examples): {id, name, description}."),
        T("component_list", "component.list").set("project").readOnly()
            .title("Component library")
            .desc("Ready-made components (grippers, conveyors, sensors, turntables …) that can be inserted into a scene."),
        T("help_topics", "help.topics").set("project").readOnly()
            .title("Help topics")
            .desc("The topics of MotionStudio's built-in guide (the same as Help › F1)."),
        T("help_get", "help.get").set("project").readOnly()
            .title("Read a help topic")
            .desc("A topic of the built-in guide as Markdown: how features work, operation types, expressions, recipes.")
            .arg("topic", str("Topic id from help_topics (\"sequences\", \"expressions\", \"recipes\" …)."), true),
    };
}

std::vector<Tool> editTools() {
    const QJsonObject rename = str("A new name (expressions that use the old one are rewritten).");
    const QJsonObject feature = object(
        "A feature on a part: {object, kind (plane | axis | circle | point), point {x, y, z} mm, direction {x, y, z} "
        "(a plane's outward normal, an axis or a round edge's axis; not for points), frame? (default world)}. "
        "object_features finds them on CAD parts.",
        {{"object", str("The part.")}, {"kind", str("", {"plane", "axis", "circle", "point"})},
         {"point", vec3("mm")}, {"direction", vec3("unit-free direction")}, {"frame", str("\"world\" (default) or an object.")}},
        {"object", "kind", "point"});
    return {
        T("signal_define", "signal.define").set("automation").idempotent()
            .title("Change a signal")
            .desc("Changes a signal's kind, type, initial value, expression, description or Modbus address, or renames it "
                  "(expressions follow). Sensors: sensor_set.")
            .arg("name", str("The signal."), true).arg("rename", rename)
            .arg("kind", str("", {"input", "internal", "derived"})).arg("type", str("", {"bool", "int", "real"}))
            .arg("value", any("Initial value (number or true/false)."))
            .arg("expression", kExpr).arg("description", str("For people."))
            .arg("address", any("Modbus address, or null to remove it.")),
        T("sensor_set", "sensor.set").set("automation").idempotent()
            .title("Change a sensor")
            .desc("Changes a sensor in place: type, mount, ray (at, direction, range) or zone (at, size, bounds), what it "
                  "detects, or its name. What is left out stays. With `frame`, give at/direction/size again.")
            .arg("name", str("The sensor."), true).arg("rename", rename)
            .arg("type", str("", {"beam", "distance", "zone", "position"}))
            .arg("mount", str("The object it is fixed to.")).arg("at", vec3("mm")).arg("direction", vec3("Ray direction."))
            .arg("range", num("Ray length, mm.")).arg("size", vec3("Zone size, mm.")).arg("bounds", boolean("Zone = the mount's box."))
            .arg("frame", str("Frame of at/direction/size (default: the mount's).")).arg("detects", str("\"any\", \"bodies\" or an object."))
            .arg("description", str("For people.")),
        T("source_set", "source.set").set("automation").idempotent()
            .title("Change a part source")
            .desc("Changes a source: template, interval (s) or trigger (expression), enable, max, whenClear, name.")
            .arg("name", str("The source."), true).arg("rename", rename)
            .arg("template", str("The object to copy.")).arg("interval", numOrExpr("Seconds between copies."))
            .arg("trigger", kExpr).arg("enable", kExpr).arg("max", integer("At most this many (0: no limit)."))
            .arg("whenClear", boolean("Wait until the spot is clear.")),
        T("sink_set", "sink.set").set("automation").idempotent()
            .title("Change a part sink")
            .desc("Changes a sink's zone, which source's copies it takes (null: any part), enable or name.")
            .arg("name", str("The sink."), true).arg("rename", rename)
            .arg("mount", str("The object it is fixed to.")).arg("at", vec3("mm")).arg("size", vec3("mm"))
            .arg("bounds", boolean("Zone = the mount's box.")).arg("frame", str("Frame of at/size."))
            .arg("source", any("A source's name, or null for any part.")).arg("enable", kExpr),
        T("sequence_set", "sequence.set").set("automation").idempotent()
            .title("Change a sequence's settings")
            .desc("Changes loop, enable and start conditions or the name of a sequence, keeping its operations. To change "
                  "operations, send the whole list again with sequence_add (replace: true).")
            .arg("name", str("The sequence."), true).arg("rename", rename)
            .arg("loop", boolean("Start again after each cycle.")).arg("enable", kExpr)
            .arg("start", str("Expression that starts a cycle (rising edge); empty: right away.")),
        T("pose_teach_on_part", "pose.teachOnPart").set("automation")
            .title("Teach a pose on a part")
            .desc("Stores where the robot's tool is now relative to a part. A moveL or moveToPose to this pose then goes there "
                  "relative to wherever the part is when it runs (or a copy a sensor sees): picking parts that arrive anywhere. "
                  "Jog the robot onto the part first (tool_move_linear).")
            .arg("name", str("Pose name."), true).arg("part", str("The part (object name, path or #id)."), true)
            .arg("robot", kRobot).arg("tool", kTool).arg("replace", boolean("Overwrite a pose with this name.")),
        T("joints_store_init", "joints.storeInit").set("mechanics").idempotent()
            .title("Keep joint values as the start")
            .desc("Stores the joints' current values as their initial values (where they start on Play and return on Reset). "
                  "Only one robot's with `robot`.")
            .arg("robot", kRobot),
        T("joints_to_init", "joints.toInit").set("mechanics").idempotent()
            .title("Joints back to the start")
            .desc("Moves the joints back to their initial values (only one robot's with `robot`), without simulating.")
            .arg("robot", kRobot),
        T("mate_add", "mate.add").set("mechanics")
            .title("Mate two parts")
            .desc("An assembly constraint: moves the `moving` part (or its subassembly) so its feature meets the `fixed` one: "
                  "flush (planes together, offset = gap), concentric (axes on one line), insert (round edges: bolt in hole), "
                  "coincident (points), parallel, perpendicular. Solves at once; mated parts keep only their free motion.")
            .arg("moving", feature, true).arg("fixed", feature, true)
            .arg("type", str("Default: the usual one for the two features.", {"flush", "concentric", "insert", "coincident", "parallel", "perpendicular"}))
            .arg("aligned", boolean("Directions the same way (level faces) instead of against each other."))
            .arg("offset", num("mm: flush gap, insert depth.")).arg("name", str("Mate name (default Mate<n>).")),
        T("mate_list", "mate.list").set("mechanics").readOnly()
            .title("List mates").desc("Every mate with its features in world coordinates and whether it is satisfied."),
        T("mate_set", "mate.set").set("mechanics").idempotent()
            .title("Change a mate").desc("Changes a mate's type, aligned, offset (mm), enabled or name, and solves again.")
            .arg("mate", str("The mate's name."), true).arg("type", str("", {"flush", "concentric", "insert", "coincident", "parallel", "perpendicular"}))
            .arg("aligned", boolean("Same-way directions.")).arg("offset", num("mm")).arg("enabled", boolean("On."))
            .arg("rename", str("New name.")),
        T("mate_remove", "mate.remove").set("mechanics").destructive()
            .title("Remove a mate").desc("Removes a mate; the parts stay where they are.")
            .arg("mate", str("The mate's name."), true),
        T("assembly_solve", "assembly.solve").set("mechanics").idempotent()
            .title("Solve the mates").desc("Moves parts until every enabled mate holds; reports the ones that conflict."),
        T("scene_raycast", "scene.raycast").set("objects").readOnly()
            .title("Cast a ray")
            .desc("What a ray from a point along a direction hits first: {hit, object, id, distance (mm), point}. Use it to find "
                  "surfaces, heights and what is in the way.")
            .arg("from", vec3("Start point, mm."), true).arg("direction", vec3("Direction."), true)
            .arg("frame", str("\"world\" (default) or an object.")).arg("range", num("Longest distance, mm."))
            .arg("ignore", str("Skip this object and everything below it.")),
        T("measure_distance", "measure.distance").set("objects").readOnly()
            .title("Measure")
            .desc("Distance between two objects' origins (or points {x, y, z} mm in the world): {distance, delta}, and for two "
                  "objects the gap between their world bounding boxes (0 when they overlap).")
            .arg("a", any("An object (name, path, #id) or a point {x, y, z} in mm."), true)
            .arg("b", any("An object or a point."), true),
        T("object_show_all", "object.showAll").set("objects").idempotent()
            .title("Show hidden objects").desc("Shows every hidden object (only below `under` if given). {shown: n}.")
            .arg("under", str("Only below this object.")),
        T("scene_export", "scene.export").set("project")
            .title("Export URDF or MJCF")
            .desc("Writes the scene as a robot description: URDF (.urdf) or MJCF (.xml, MuJoCo), with a meshes/ folder of STL "
                  "files next to it. Joint values are taken as 0.")
            .arg("path", str("Absolute path of the file to write."), true)
            .arg("format", str("Default: from the file's extension.", {"urdf", "mjcf"})),
        T("template_open", "template.open").set("project").destructive()
            .title("Open a starter project")
            .desc("Replaces the scene with a shipped template (template_list): a working example to learn from or start with. "
                  "Fails with \"unsaved\" if the open project has unsaved changes unless discard is true (ask first).")
            .arg("template", str("Its id or name (\"robot_cell\")."), true)
            .arg("discard", boolean("Throw away unsaved changes (ask the user first).")),
        T("component_insert", "component.insert").set("project")
            .title("Insert a component")
            .desc("Adds a library component (component_list: grippers, conveyors, sensors …) with its joints, actuators and "
                  "sensors; clashing names get a suffix. Returns its top object.")
            .arg("component", str("Its id or name (\"parallel_gripper\")."), true)
            .arg("parent", str("Put it under this object.")).arg("position", pose("Where (in the parent's frame or `frame`)."))
            .arg("frame", kPlaceFrame),
    };
}

std::vector<Tool> simulationTools() {
    return {
        T("sim_state", "sim.state").set("simulation").readOnly()
            .title("Simulation state")
            .desc("{active (between Play/Step and Reset), running, time (s), speed}."),
        T("sim_play", "sim.play").set("simulation").idempotent()
            .title("Play")
            .desc("Starts or resumes the simulation. Fails with \"simulation\" and the automation's problems if it can't start."),
        T("sim_pause", "sim.pause").set("simulation").idempotent()
            .title("Pause").desc("Pauses the simulation (it stays active: the scene still can't be edited)."),
        T("sim_reset", "sim.reset").set("simulation").idempotent()
            .title("Reset")
            .desc("Stops the simulation and puts everything back where it was before Play. Needed before editing the scene. "
                  "Cancels every motion."),
        T("sim_speed", "sim.speed").set("simulation").idempotent()
            .title("Simulation speed")
            .desc("Sets how fast simulation time runs: 1 = real time, up to 20.")
            .arg("factor", num("0.05 … 20."), true),
        T("sim_wait", "sim.wait").set("simulation").timeout(600)
            .title("Let time pass")
            .desc("Runs the simulation for this many simulation seconds, then answers {time}.")
            .arg("seconds", num("Simulation seconds."), true),
    };
}

std::vector<Tool> robotTools() {
    const QJsonObject target = pose("The target. Absolute: fields left out keep the tool's current values (no rotation given: "
                                    "orientation kept). Relative: fields left out are 0. Rotation needs 6+ joints.");
    auto toolMove = [&](const QString& name, const QString& method, const QString& title, const QString& desc, const QString& speed) {
        return T(name, method).set("robots").motion()
            .title(title).desc(desc)
            .arg("robot", kRobot).arg("tool", kTool)
            .arg("target", target, true)
            .arg("frame", kFrame)
            .arg("relative", boolean("Move by `target` instead of to it (default false)."))
            .arg("base", str("Only the joints below this object move."))
            .arg("speed", num(speed))
            .arg("wait", kWait);
    };
    return {
        T("scene_robots", "scene.robots").set("robots").readOnly()
            .title("List robots")
            .desc("Every machine with actuated joints: [{name, path, joints, tools, walks}]. Any object with actuated joints below "
                  "it works as a robot."),
        T("robot_info", "robot.info").set("robots").readOnly()
            .title("Describe a robot")
            .desc("{name, path, joints: [{name, type, unit, value, min, max | continuous, speed, acceleration}], tools, poses, walks}.")
            .arg("robot", kRobot, true),
        T("robot_joints", "robot.joints").set("robots").readOnly()
            .title("Joint values")
            .desc("{actuator: value} in degrees or mm.")
            .arg("robot", kRobot, true),
        T("actuator_get", "actuator.get").set("robots").readOnly()
            .title("Read an actuator")
            .desc("{name, unit, value} of any actuator in the scene, in degrees or mm.")
            .arg("name", str("Actuator name."), true),
        T("tool_pose", "tool.pose").set("robots").readOnly()
            .title("Tool pose")
            .desc("Where the robot's tool is: {x, y, z, rx, ry, rz} (mm, degrees) in `frame`.")
            .arg("robot", kRobot).arg("tool", kTool).arg("frame", kPoseFrame)
            .arg("base", str("Measure against the joints below this object only.")),
        T("robot_move_joints", "robot.moveJoints").set("robots").motion()
            .title("Move joints")
            .desc("Moves actuators to values (degrees or mm), synchronised. Without robot, any actuator in the scene can be named. "
                  "Starts the simulation if needed.")
            .arg("robot", kRobot)
            .arg("joints", map("{actuator: value}.", num("")), true)
            .arg("relative", boolean("Move by these amounts."))
            .arg("speed", num("% of each actuator's speed (≤ 100)."))
            .arg("wait", kWait),
        T("robot_move_to_pose", "robot.moveToPose").set("robots").motion()
            .title("Move to a pose")
            .desc("Moves the robot to a taught pose (robot_info lists its poses).")
            .arg("robot", kRobot)
            .arg("pose", str("The pose's name."), true)
            .arg("speed", num("% of the actuators' speeds."))
            .arg("wait", kWait),
        T("robot_home", "robot.home").set("robots").motion()
            .title("Go home")
            .desc("Moves to the pose \"<robot> Home\", else \"Home\".")
            .arg("robot", kRobot, true).arg("speed", num("%")).arg("wait", kWait),
        toolMove("tool_move_linear", "tool.moveL", "Move the tool in a straight line",
                 "Moves the tool along a straight line (orientation turns evenly) to or by a target (mm, degrees; Y is up, so "
                 "{\"y\": 50} with relative: true is 50 mm up). Starts the simulation if it isn't running (no sim_play needed). "
                 "Fails with out_of_reach if any point on the line can't be reached.", "mm/s (default 250)."),
        toolMove("tool_move_joint", "tool.moveJ", "Move the tool to a pose (joint move)",
                 "Solves the target (trying several start configurations) and makes a synchronised joint move: the path is not "
                 "straight, but it reaches places a straight line can't. Starts the simulation if it isn't running.", "% of the joints' speeds."),
        T("robot_stop", "robot.stop").set("robots").destructive()
            .title("Stop robots")
            .desc("Stops the robot's motions (all motions without robot) at once; the joints brake and hold. {stopped: n}.")
            .arg("robot", kRobot),
        T("actuator_run", "actuator.run").set("robots")
            .title("Run an actuator at a speed")
            .desc("Runs an actuator continuously (a conveyor roller, a turntable): deg/s or mm/s; 0 stops.")
            .arg("name", str("Actuator name."), true)
            .arg("speed", num("deg/s or mm/s; 0 stops."), true),
        T("motion_status", "motion.status").set("robots").readOnly()
            .title("Motion status")
            .desc("{motion, state (queued, running, done, failed, cancelled), progress 0–1, code?, error?}.")
            .arg("motion", integer("The motion id."), true),
        T("motion_wait", "motion.wait").set("robots").timeout(600)
            .title("Wait for a motion")
            .desc("Waits until a motion ends; an error if it failed, was cancelled or the timeout (simulation s) ran out.")
            .arg("motion", integer("The motion id."), true)
            .arg("timeout", num("Simulation seconds.")),
        T("motion_cancel", "motion.cancel").set("robots").destructive()
            .title("Cancel a motion")
            .desc("Stops a motion; its joints brake and hold.")
            .arg("motion", integer("The motion id."), true),
    };
}

std::vector<Tool> walkingTools() {
    const QJsonObject frame = str("\"world\" (default), \"robot\" (where it stands when the walk starts: x ahead, z to its right), or an object.");
    return {
        withGait(T("humanoid_walk", "humanoid.walk").set("walking").motion()
            .title("Walk")
            .desc("Walks a legged robot forward/back, sideways and/or turning (a turn with a distance walks an arc). Kinematic: it can't fall.")
            .arg("robot", kRobot, true)
            .arg("forward", num("mm (negative: back)."))
            .arg("sideways", num("mm to its left."))
            .arg("turn", num("degrees to its left."))
            .arg("wait", kWait)),
        withGait(T("humanoid_walk_to", "humanoid.walkTo").set("walking").motion()
            .title("Walk to a place")
            .desc("Walks to a point on the floor (facing the way it goes), then turns to `heading` if given.")
            .arg("robot", kRobot, true)
            .arg("x", num("mm"), true).arg("z", num("mm"), true)
            .arg("heading", num("degrees about +Y (0 faces +X, positive turns left)."))
            .arg("frame", frame).arg("wait", kWait)),
        withGait(T("humanoid_walk_path", "humanoid.walkPath").set("walking").motion()
            .title("Walk a path")
            .desc("Walks through points on the floor, corners rounded.")
            .arg("robot", kRobot, true)
            .arg("points", array("Points {x, z} in mm.", object("", {{"x", num("mm")}, {"z", num("mm")}}, {"x", "z"})), true)
            .arg("heading", num("degrees at the end."))
            .arg("frame", frame).arg("wait", kWait)),
        withGait(T("humanoid_steps", "humanoid.steps").set("walking").motion()
            .title("Take footsteps")
            .desc("Takes the given footsteps: each is the place {x, z, heading} the robot would stand at with that foot on its home "
                  "spot; feet alternate; at most a leg's length and a quarter turn apart.")
            .arg("robot", kRobot, true)
            .arg("steps", array("Footsteps.", object("", {{"x", num("mm")}, {"z", num("mm")}, {"heading", num("degrees")}}, {"x", "z"})), true)
            .arg("first", str("The first foot.", {"left", "right"}))
            .arg("frame", frame).arg("wait", kWait)),
        T("humanoid_stop", "humanoid.stop").set("walking")
            .title("Stop walking")
            .desc("Ends the walk after the step under way, feet together (queued walks are cancelled).")
            .arg("robot", kRobot, true),
        T("humanoid_state", "humanoid.state").set("walking").readOnly()
            .title("Walking state")
            .desc("{x, z, heading, walking, motion?, step?, steps?, legs {left, right, length, hipWidth}, gait}.")
            .arg("robot", kRobot, true),
    };
}

std::vector<Tool> motionTools() {
    return {
        T("take_start", "take.start").set("motions")
            .title("Start recording a take")
            .desc("Records the robot every scan (or at `rate` per second) while the simulation runs. Returns {take, columns}.")
            .arg("robot", kRobot, true)
            .arg("rate", num("Samples per second (0: every scan).")),
        T("take_status", "take.status").set("motions").readOnly()
            .title("Take status").desc("{take, robot, frames, duration}.")
            .arg("take", integer("The take id from take_start."), true),
        T("take_stop", "take.stop").set("motions")
            .title("Stop a take")
            .desc("Ends a take and returns {rate, columns, rows, kept?} (t, the root's x y z rx ry rz, walking columns, then one per actuator).")
            .arg("take", integer("The take id from take_start."), true)
            .arg("keep", str("Also keep it in the project as a motion clip with this name (Play Motion operations, clip_train)."))
            .arg("replace", boolean("Overwrite a clip with that name.")),
        T("robot_play", "robot.play").set("motions").motion()
            .title("Play rows of motion")
            .desc("Plays rows like a take's: column t (s) is required; columns named after actuators set those joints; x y z rx ry rz "
                  "(or x z heading) move the robot's top object.")
            .arg("robot", kRobot, true)
            .arg("columns", array("Column names.", str("")), true)
            .arg("rows", array("Rows of numbers, one per column.", array("", num(""))), true)
            .arg("relative", boolean("Start where the robot stands now."))
            .arg("speed", num("× the recorded pace."))
            .arg("place", boolean("false: play the joints only."))
            .arg("wait", kWait),
    };
}

std::vector<Tool> viewTools() {
    const QJsonObject size = integer("Pixels; give width or height (the other follows the viewport's shape) or both.");
    return {
        T("view_screenshot", "view.screenshot").set("view").readOnly()
            .title("Look at the 3D view")
            .desc("A picture of the app's 3D view (what the user sees, without selection highlights), at most 1280 wide unless asked: "
                  "use it to check what you built or moved. Set the camera first with view_preset, view_fit or view_camera. "
                  "Needs the app window (not a headless engine).")
            .arg("width", size).arg("height", size)
            .arg("fit", boolean("Frame the whole scene instead of the current view."))
            .arg("path", str("Also save the PNG here (absolute path); then the picture is only returned with inline: true."))
            .arg("inline", boolean("Return the picture as well when saving it."))
            .run([](std::shared_ptr<ToolCall> c) {
                c->api("view.screenshot", c->args, [c](const QJsonObject& r) {
                    if (r.contains("error")) return c->failApi(r.value("error").toObject());
                    QJsonObject o = r.value("result").toObject();
                    QJsonArray content;
                    if (o.contains("data"))
                        content.append(QJsonObject{{"type", "image"}, {"data", o.value("data")}, {"mimeType", o.value("mimeType")}});
                    o.remove("data");
                    content.append(QJsonObject{{"type", "text"}, {"text", QString::fromUtf8(QJsonDocument(o).toJson(QJsonDocument::Compact))}});
                    c->finishContent(content, o);
                });
            }),
        T("view_camera", "view.camera").set("view").idempotent()
            .title("Set or read the camera")
            .desc("Reads the camera (target, distance, eye, direction, up in mm, projection) or sets any of it: eye + target to "
                  "look from a point, or direction (from the eye towards the target), distance, projection.")
            .arg("target", vec3("Point looked at, mm.")).arg("eye", vec3("Camera position, mm."))
            .arg("direction", vec3("Viewing direction.")).arg("up", vec3("Up on screen (default +Y)."))
            .arg("distance", num("Eye to target, mm.")).arg("projection", str("", {"orthographic", "perspective"})),
        T("view_fit", "view.fit").set("view").idempotent()
            .title("Frame objects")
            .desc("Zooms the view onto objects (with everything below them), or onto the whole scene, keeping the view direction.")
            .arg("object", str("An object (name, path or #id).")).arg("objects", array("Several objects.", str(""))),
        T("view_preset", "view.preset").set("view").idempotent()
            .title("Standard view")
            .desc("Looks from a standard direction and frames the scene: front (along -Z), back, top, bottom, right (along -X), left, home (3/4 view).")
            .arg("view", str("", {"front", "back", "top", "bottom", "left", "right", "home"}), true),
        T("view_projection", "view.projection").set("view").idempotent()
            .title("Orthographic or perspective")
            .desc("Reads or sets the projection (the user's View › Projection choice).")
            .arg("projection", str("", {"orthographic", "perspective"})),
        T("view_section", "view.section").set("view").idempotent()
            .title("Section view")
            .desc("Cuts the view with a plane to see inside assemblies (only the picture; nothing changes in the model). Giving "
                  "an axis or position turns it on; enabled: false turns it off.")
            .arg("enabled", boolean("On or off.")).arg("axis", str("Plane normal.", {"x", "y", "z"}))
            .arg("position", num("Where along the axis, mm (world).")).arg("flip", boolean("Keep the other side.")),
        T("selection_get", "selection.get").set("view").readOnly()
            .title("What is selected").desc("The object the user has selected (or null)."),
        T("selection_set", "selection.set").set("view").idempotent()
            .title("Select an object")
            .desc("Selects an object (the app shows it in the hierarchy and the properties), or clears the selection with null.")
            .arg("object", any("An object (name, path, #id), or null.")),
        T("edit_undo", "edit.undo").set("view")
            .title("Undo").desc("Undoes the last edits (the user's or yours), like Ctrl+Z. Not while simulating.")
            .arg("steps", integer("How many (default 1).")),
        T("edit_redo", "edit.redo").set("view")
            .title("Redo").desc("Redoes undone edits, like Ctrl+Shift+Z.")
            .arg("steps", integer("How many (default 1).")),
        T("edit_history", "edit.history").set("view").readOnly()
            .title("Undo history").desc("How many steps can be undone and redone, whether there are unsaved changes, and the file."),
        T("app_panel", "app.panel").set("view").idempotent()
            .title("Show or hide a panel")
            .desc("Shows or hides the app's hierarchy, properties, automation, OPC UA client or AI agents panel; without arguments, which are open.")
            .arg("panel", str("", {"hierarchy", "properties", "automation", "opcuaClient", "agents"}))
            .arg("visible", boolean("Show (default) or hide.")),
        T("video_export", "video.export").set("view").timeout(1800)
            .title("Export a video of the run")
            .desc("Renders the recorded run (from Play) to MP4 or GIF (needs ffmpeg) or a folder of PNG frames, like the "
                  "timeline's Export Video. Takes a while for long runs.")
            .arg("path", str("Absolute path: a .mp4 / .gif file, or a folder for PNG frames."), true)
            .arg("format", str("Default: from the extension.", {"mp4", "gif", "png"}))
            .arg("fps", integer("Frames per second (default 30).")).arg("width", size).arg("height", size)
            .arg("fit", boolean("Frame the whole scene (default true); false: what the viewport shows."))
            .arg("from", num("Start, s of the recording.")).arg("to", num("End, s.")),
    };
}

std::vector<Tool> ioTools() {
    const QJsonObject any_ = boolean("Listen on every network interface (a PLC on another machine); default: this computer only.");
    const QJsonObject node = str("A node id: \"ns=1;s=Start\", \"ns=4;s=MAIN.bStart\", \"i=85\".");
    return {
        T("modbus_status", "modbus.status").set("io").readOnly()
            .title("Modbus status")
            .desc("Whether the Modbus TCP server runs (port, clients, requests) and the register map: each addressed signal's "
                  "table (coil, discrete input, holding or input register), address and words, plus overlapping addresses."),
        T("modbus_start", "modbus.start").set("io").openWorld()
            .title("Start the Modbus server")
            .desc("Starts (or restarts) the Modbus TCP server so a PLC can read and write signals. Port 502 needs admin rights on Linux.")
            .arg("port", integer("Default 5020.")).arg("any", any_),
        T("modbus_stop", "modbus.stop").set("io").idempotent().title("Stop the Modbus server").desc("Stops the Modbus TCP server."),
        T("modbus_assign", "modbus.assign").set("io")
            .title("Give signals Modbus addresses")
            .desc("Every signal without an address gets the next free one in its table. Returns the map (modbus_status)."),
        T("opcua_status", "opcua.status").set("io").readOnly()
            .title("OPC UA server status")
            .desc("Whether the OPC UA server runs: endpoint, sessions, how many nodes it publishes, inputs held from client writes."),
        T("opcua_start", "opcua.start").set("io").openWorld()
            .title("Start the OPC UA server")
            .desc("Publishes every signal, actuator and status value as OPC UA variables (Input signals writable) with "
                  "/Simulation Play/Pause/Reset methods, for PLCs, SCADA and HMIs.")
            .arg("port", integer("Default 4840.")).arg("any", any_),
        T("opcua_stop", "opcua.stop").set("io").idempotent().title("Stop the OPC UA server").desc("Stops the OPC UA server."),
        T("opcua_nodes", "opcua.nodes").set("io").readOnly()
            .title("OPC UA node list")
            .desc("What the OPC UA server publishes for the current definitions: node id, path, type, writable, description; "
                  "as CSV with csv: true (to map tags on the PLC side).")
            .arg("csv", boolean("As CSV text.")),
        T("opcua_client_status", "opcuaClient.status").set("io").readOnly()
            .title("OPC UA client status").desc("Whether the OPC UA client is connected, and to what."),
        T("opcua_client_connect", "opcuaClient.connect").set("io").openWorld()
            .title("Connect to an OPC UA server")
            .desc("Connects MotionStudio's OPC UA client to any server: a PLC, an HMI, or MotionStudio's own (opcua_start first).")
            .arg("url", str("opc.tcp://host:port"), true).arg("timeout", num("Seconds (default 10).")),
        T("opcua_client_disconnect", "opcuaClient.disconnect").set("io").idempotent()
            .title("Disconnect the OPC UA client").desc("Closes the client's connection."),
        T("opcua_client_browse", "opcuaClient.browse").set("io").readOnly().openWorld()
            .title("Browse an OPC UA server")
            .desc("The children of a node (default the Objects folder): node id, name, kind (object, variable, method).")
            .arg("node", node),
        T("opcua_client_read", "opcuaClient.read").set("io").readOnly().openWorld()
            .title("Read an OPC UA value")
            .desc("A variable's value, OPC UA type, status and whether it is writable. It stays subscribed: later reads are instant.")
            .arg("node", node, true),
        T("opcua_client_write", "opcuaClient.write").set("io").openWorld()
            .title("Write an OPC UA value")
            .desc("Writes a variable on the connected server, converted to the node's own type.")
            .arg("node", node, true).arg("value", any("true/false, a number or a string."), true),
        T("opcua_client_call", "opcuaClient.call").set("io").openWorld()
            .title("Call an OPC UA method")
            .desc("Calls a method without arguments (MotionStudio's: object ns=1;s=/Simulation, method ns=1;s=/Simulation/Play).")
            .arg("object", str("The object node id that has the method."), true).arg("method", str("The method node id."), true),
    };
}

std::vector<Tool> builderTools() {
    const QJsonObject where = pose("Where it stands (mm, degrees) in the parent's frame or `frame`; default the origin.");
    return {
        T("robot_presets", "robot.presets").set("builders").readOnly()
            .title("Robot presets")
            .desc("The Robot Builder's presets: 6-axis arms, cobots, SCARAs, palletizers … {name, description, kind, axes, tool}."),
        T("robot_spec_defs", "robot.specDefs").set("builders").readOnly()
            .title("What a robot spec holds")
            .desc("For a kind or a preset: its full spec (API units), the dimensions with symbol, meaning and range (mm), the axes "
                  "with defaults (degrees, mm for sliding ones), styles, tools and colour schemes. Read it before robot_build with a spec.")
            .arg("kind", str("", {"articulated", "scara", "palletizer"}))
            .arg("preset", str("A preset's name (or part of it).")),
        T("robot_build", "robot.build").set("builders")
            .title("Build a robot")
            .desc("Builds an industrial robot (with tool, actuators, a Home pose, gripper signals) from a preset and/or a spec, like "
                  "Tools › Robot Builder. `spec` is laid over the preset: give only what changes ({dims: {a2: 600}, tool: \"suctionCup\", "
                  "axes: [{min: -90, max: 90}], prefix: \"R\"}). Returns its object, actuators, tools and what it added.")
            .arg("preset", str("A preset's name or part of it (\"6-axis\", \"SCARA\", \"palletizer\", \"cobot\"); robot_presets lists them."))
            .arg("spec", object("Changes to the preset (see robot_spec_defs): kind, name, prefix, dims {key: mm}, axes [{min, max, speed, accel, home}], "
                                "style, tool, scheme, linkScale, toolScale."))
            .arg("name", str("The robot's name (its top object)."))
            .arg("parent", str("Put it under this object.")).arg("position", where).arg("frame", kPlaceFrame),
        T("humanoid_presets", "humanoid.presets").set("builders").readOnly()
            .title("Humanoid presets").desc("The Humanoid Builder's presets: {name, description, base, height (mm), actuators}."),
        T("humanoid_spec_defs", "humanoid.specDefs").set("builders").readOnly()
            .title("What a humanoid spec holds")
            .desc("The humanoid spec (of a preset or the default): dimensions (mm), the joint catalogue (key, group, what + does, "
                  "defaults), bases, hands, styles, colour schemes.")
            .arg("preset", str("A preset's name or part of it.")).arg("base", str("", {"legs", "pedestal"})),
        T("humanoid_build", "humanoid.build").set("builders")
            .title("Build a humanoid")
            .desc("Builds a humanoid robot (legs that can walk, or an upper body on a pedestal; mitten, gripper or five-finger hands) "
                  "from a preset and/or a spec, like Tools › Humanoid Builder. It faces +X. Without demo it gets only a Home pose.")
            .arg("preset", str("A preset's name or part of it (\"Full-size\" …); humanoid_presets lists them."))
            .arg("spec", object("Changes (see humanoid_spec_defs): base, hand, style, scheme, bulk, dims {key: mm}, "
                                "joints {key: {enabled, min, max, home, speed, accel}}."))
            .arg("name", str("Its name.")).arg("height", num("Scale it to this height, mm (300 … 3000)."))
            .arg("demo", boolean("Also build demo poses (wave, bow …) and a looping demo sequence that runs on Play."))
            .arg("parent", str("Put it under this object.")).arg("position", where).arg("frame", kPlaceFrame),
        T("robot_analyze", "robot.analyze").set("builders").readOnly()
            .title("Analyse a robot")
            .desc("Workspace and kinematics of any robot: reach (mm from the base axis), height range, working volume (m³), base "
                  "sweep, each axis's range, speed, 90° move time and DH parameters (a, alpha, d), and for the current pose its "
                  "dexterity (0 = singular), manipulability and warnings (singularities, axes at limits).")
            .arg("robot", kRobot, true).arg("tool", kTool)
            .arg("samples", integer("Poses sampled (500 … 100000, default 8000); more is finer and slower.")),
    };
}

std::vector<Tool> clipTools() {
    const QJsonObject replace = boolean("Overwrite a clip with this name.");
    const QJsonObject robotOpt = str("The robot it belongs to (default: the one the CSV names, else the one whose actuators fit its columns).");
    return {
        T("clip_add", "clip.add").set("motions")
            .title("Add a motion clip")
            .desc("Keeps a motion in the project as a clip (Motions tab), from rows like a take's (t in s, then actuator names in "
                  "degrees / mm, optionally x y z rx ry rz) or CSV text. Play it with a Play Motion operation or train on it.")
            .arg("name", str("Clip name."), true).arg("robot", robotOpt)
            .arg("columns", array("Column names: t first.", str("")))
            .arg("rows", array("Rows of numbers, one per column.", array("", num(""))))
            .arg("csv", str("The take as CSV text instead of columns and rows."))
            .arg("rate", num("Samples per second it was recorded at.")).arg("replace", replace),
        T("clip_import", "clip.import").set("motions")
            .title("Import a CSV clip")
            .desc("Reads a take saved as CSV (by Record Values, a library's Recording.save, or your own program) into a clip.")
            .arg("path", str("Absolute path of the .csv file."), true).arg("name", str("Clip name (default: the file's name)."))
            .arg("robot", robotOpt).arg("replace", replace),
        T("clip_get", "clip.get").set("motions").readOnly()
            .title("Read a clip")
            .desc("A clip or learned motion: robot, duration, columns (learned: its clips and joints); with rows: true, the data "
                  "(a learned motion's clip is generated).")
            .arg("name", str("Clip or learned motion."), true).arg("rows", boolean("Include the rows."))
            
            .arg("clip", str("For a learned motion: which of its clips (default: the first)."))
            .arg("blendClip", str("For a learned motion: a second clip blended in."))
            .arg("blend", num("0 … 1: how much of blendClip."))
            .arg("duration", num("Seconds (default: the clip's own length)."))
            .arg("rate", num("Rows per second (default 50).")),
        T("clip_export", "clip.export").set("motions")
            .title("Export a clip as CSV")
            .desc("Writes a clip (or a learned motion's clip) as a CSV take.")
            .arg("name", str("Clip or learned motion."), true).arg("path", str("Absolute path of the .csv to write."), true)
            
            .arg("clip", str("For a learned motion: which of its clips (default: the first)."))
            .arg("blendClip", str("For a learned motion: a second clip blended in."))
            .arg("blend", num("0 … 1: how much of blendClip."))
            .arg("duration", num("Seconds (default: the clip's own length)."))
            .arg("rate", num("Rows per second (default 50).")),
        T("clip_generate", "clip.generate").set("motions")
            .title("Generate a clip from a learned motion")
            .desc("Makes a new clip from a learned motion: one of its clips at any length, or two blended.")
            .arg("model", str("The learned motion."), true).arg("name", str("New clip's name."))
            .arg("robot", str("Default: the model's robot."))
            
            .arg("clip", str("For a learned motion: which of its clips (default: the first)."))
            .arg("blendClip", str("For a learned motion: a second clip blended in."))
            .arg("blend", num("0 … 1: how much of blendClip."))
            .arg("duration", num("Seconds (default: the clip's own length)."))
            .arg("rate", num("Rows per second (default 50).")),
        T("clip_train", "clip.train").set("motions").timeout(1800)
            .title("Train a motion model")
            .desc("Trains a learned motion (a small neural network, like Motions › Train…) on clips of one robot: it can then play "
                  "each at any length or blend two (clip_generate, Play Motion). Answers when done: seconds (quick) to minutes (thorough).")
            .arg("motions", array("Clip names (all of one robot).", str("")))
            .arg("robot", str("Instead of motions: every clip of this robot."))
            .arg("name", str("The learned motion's name.")).arg("quality", str("Passes: quick 150, standard 400 (default), thorough 1200.", {"quick", "standard", "thorough"}))
            .arg("epochs", integer("Exact number of passes (10 … 20000) instead of quality.")),
    };
}

} // namespace

const std::vector<std::pair<QString, QString>>& toolsets() {
    static const std::vector<std::pair<QString, QString>> s = {
        {"session", "Connecting to MotionStudio: status, open the app, start a headless engine"},
        {"project", "Projects: open, save, import CAD, export URDF/MJCF, templates, components, help, check"},
        {"objects", "Scene objects: list, add, move, group, bounds, CAD features, measuring, ray casts"},
        {"mechanics", "Joints, actuators, couplings, rigid bodies, conveyor belts, assembly mates"},
        {"automation", "Signals, sensors, poses, sequences, part sources and sinks, expressions"},
        {"simulation", "Play, pause, reset, step, wait; sequence and runtime status, sensors, the timeline, collisions"},
        {"robots", "Robots: joints, tool poses, joint and linear moves"},
        {"walking", "Legged robots: walk, walk to, paths, footsteps"},
        {"view", "The app's 3D view: screenshots, camera, section; selection, undo, panels, video export"},
        {"io", "PLC connections: Modbus TCP server, OPC UA server, OPC UA client"},
        {"builders", "Build robots and humanoids from presets, analyse a robot's reach"},
        {"motions", "Takes and clips: record, play, import, export, train motion models"},
    };
    return s;
}

const QStringList& methodsWithoutTool() {
    static const QStringList m = {"hello"};
    return m;
}

std::vector<Tool> apiTools() {
    std::vector<Tool> all;
    for (auto group : {projectTools(), objectTools(), mechanicsTools(), automationTools(), readTools(), editTools(), simulationTools(),
                       robotTools(), walkingTools(), motionTools(), builderTools(), clipTools(), ioTools(), viewTools()})
        for (Tool& t : group) all.push_back(std::move(t));
    return all;
}

} // namespace mcp
