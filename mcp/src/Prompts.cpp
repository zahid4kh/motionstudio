// Guided workflows an agent (or its user) can pick: each is a ready-made
// request that names the tools and the order that work.
#include "McpServer.h"
#include "Resources.h"

namespace mcp {

void addStandardPrompts(McpServer& server) {
    server.addPrompt({"build_twin_from_step", "Build a digital twin from CAD",
                      "Import a STEP model and turn it into a working digital twin: joints, physics, sensors and logic.",
                      {{"path", "Absolute path of the .step/.stp file", true},
                       {"upAxis", "The model's up axis: z (most CAD) or y", false},
                       {"behaviour", "What the machine should do", false}},
                      [](const QJsonObject& a) {
        return QString(
            "Build a MotionStudio digital twin from the CAD file %1 (up axis: %2).\n"
            "What it should do: %3\n\n"
            "Work like this:\n"
            "1. studio_status; if the open project has unsaved changes, ask before discarding them.\n"
            "2. scene_import the file, then scene_objects with depth 1–2 to learn its structure. Screenshots (view_screenshot) help "
            "if the app is open.\n"
            "3. Group parts that move together (object_group), find axes with object_features (round edges and faces), "
            "and add joints with joint_add (an actuator comes with each).\n"
            "4. Make loose parts rigid bodies (body_set), conveyor surfaces belts (belt_set).\n"
            "5. Add signals and sensors (signal_add, sensor_add), poses (pose_add) and the sequence that runs the machine "
            "(sequence_add).\n"
            "6. scene_check until it reports no problems, then sim_play, watch signals and sequence status, sim_reset and fix.\n"
            "7. Save with scene_save when the user agrees.\n"
            "Explain what you built at the end.")
            .arg(a.value("path").toString(), a.value("upAxis").toString("z"),
                 a.value("behaviour").toString("work it out from the parts' names and ask the user when unsure"));
    }});
    server.addPrompt({"debug_simulation", "Find out why the simulation misbehaves",
                      "Diagnose why Play fails, or why something doesn't move or a sequence stalls.",
                      {{"symptom", "What goes wrong", false}},
                      [](const QJsonObject& a) {
        return QString(
            "The MotionStudio simulation misbehaves: %1\n\n"
            "Diagnose it step by step:\n"
            "1. scene_check: any problem listed stops Play; explain each.\n"
            "2. scene_info and signal_list: what exists; sequence_get for the sequences involved.\n"
            "3. sim_reset, sim_play, then sim_wait a few seconds and read signals (signal_get) and actuators (actuator_get) to see "
            "where it stops. Remember: position actuators hold until an operation or binding gives them a target; only enabled "
            "speed actuators run by themselves.\n"
            "4. Report the cause and propose the smallest fix; apply it only after the user agrees, after sim_reset.")
            .arg(a.value("symptom").toString("not described"));
    }});
    server.addPrompt({"explain_scene", "Explain the open scene",
                      "Describe what the open MotionStudio scene contains and how its automation works.", {},
                      [](const QJsonObject&) {
        return QString(
            "Explain the scene open in MotionStudio to me: call scene_info, scene_robots and signal_list, read each sequence "
            "with sequence_get, and describe the machine, its moving parts, its signals and sensors, and what happens step by step "
            "when it runs. Keep it short and concrete.");
    }});
    server.addPrompt({"move_robot", "Move a robot",
                      "Move a robot's tool to a place, safely and step by step.",
                      {{"robot", "The robot (scene_robots lists them)", false}, {"goal", "Where it should go", true}},
                      [](const QJsonObject& a) {
        return QString(
            "Move the robot %1 so that: %2\n\n"
            "Use robot_info and tool_pose to learn its joints, limits and where the tool is (mm, degrees, Y up, in the robot's "
            "base frame unless a frame is given). Prefer tool_move_linear for short straight moves and tool_move_joint when a "
            "straight line fails with out_of_reach. Report the final tool_pose.")
            .arg(a.value("robot").toString("(the only robot)"), a.value("goal").toString());
    }});
}

} // namespace mcp
