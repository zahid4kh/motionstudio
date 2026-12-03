// What MotionStudio ships with: starter projects (templates), the component
// library and the help topics. The files are Qt resources in the core library
// (core.qrc), so the app, motionstudio-server and the API all have them.
#include "Catalog.h"
#include <QFile>
#include <QFileInfo>

static void initCoreResources() { Q_INIT_RESOURCE(core); }

namespace catalog {

void initResources() {
    static const bool done = [] { initCoreResources(); return true; }();
    (void)done;
}

QString Entry::id() const { return QFileInfo(path).completeBaseName(); }

const QList<Entry>& templates() {
    static const QList<Entry> list = {
    {
        "Robotic Arm — Pick & Place",
        "3-axis arm running a looping pick & place sequence built from poses,\n"
        "parallel moves, waits and signal actions. Press Play, then switch Start ON\n"
        "in the Automation panel's Runtime tab. Stop holds after the current step.",
        ":/templates/robotic_arm.mstudio",
        "bot"
    },
    {
        "Sensor & Gripper Cell",
        "A belt carries parts until a beam sensor sees one (its speed binding stops it);\n"
        "a gantry lowers, grips whatever its gripper zone detects, and drops it in a bin.\n"
        "Needs MuJoCo for the parts to ride the belt and fall. Press Play.",
        ":/templates/sensor_cell.mstudio",
        "hand-grab"
    },
    {
        "Part Flow Cell — Source, Sink & Vision Pick",
        "A source feeds a box onto the belt every 4 s; a laser measures each one's height.\n"
        "A position sensor finds where the box stopped and the gantry picks it there\n"
        "(MoveL to a pose taught on the part), then drops it in a bin whose sink takes it.\n"
        "Needs MuJoCo for the parts to ride the belt and fall. Press Play.",
        ":/templates/part_flow_cell.mstudio",
        "boxes"
    },
    {
        "6-Axis Robot Cell",
        "A six-axis robot inside a fenced cell: a source feeds parts on the infeed belt,\n"
        "the robot finds each one, picks it from above with straight-line moves and sets\n"
        "it on the outfeed. Opening the door (OpenDoor) holds the robot. Needs MuJoCo for\n"
        "the parts to ride the belts. Press Play, then switch Start ON.",
        ":/templates/robot_cell.mstudio",
        "bot"
    },
    {
        "Humanoid Patrol",
        "A humanoid walks round four spots on the floor with Walk operations, waving at\n"
        "the first and bowing at the third. Move a spot and it walks there instead;\n"
        "change Speed to walk faster. Programs can walk it too (Tools › Robot API).\n"
        "Press Play, then switch Start ON.",
        ":/templates/humanoid_patrol.mstudio",
        "footprints"
    },
    {
        "Indexing Table",
        "A turntable indexes 90° (target = Table.target + 90), then a press stamps\n"
        "the part and retracts. A derived Safe signal interlocks the table; a counter\n"
        "tracks parts. Press Play, then switch Start ON.",
        ":/templates/indexing_table.mstudio",
        "disc-3"
    },
    {
        "Simple Pendulum",
        "A looping two-operation sequence swings the bob between ±Amplitude.\n"
        "Change Amplitude live from the Runtime tab.",
        ":/templates/simple_pendulum.mstudio",
        "timer"
    },
    {
        "Solar System",
        "Continuous speed-mode actuators with expression bindings:\n"
        "speed = 20 · TimeWarp, active = !Hold. Try them in the Runtime tab.",
        ":/templates/solar_system.mstudio",
        "orbit"
    },
    {
        "Spinning Top",
        "A disc driven in speed mode with acceleration ramps; the Fast input\n"
        "switches its bound speed between 180 and 720 °/s.",
        ":/templates/spinning_top.mstudio",
        "rotate-cw"
    },
    {
        "Crank Arm",
        "A crank turning at 60 °/s while the Run input is on, ramping up and down.",
        ":/templates/crank_arm.mstudio",
        "cog"
    },
    };
    return list;
}

const QList<Entry>& components() {
    static const QList<Entry> list = {
    {
        "Parallel Gripper",
        "Two fingers closed by one actuator (Fingers, 0 to 0.035 m); the right finger\n"
        "follows the left through a coupling. A zone sensor InGripper sees a part between\n"
        "them. Parent it under a robot's flange, then Grip with Part \"Detected by InGripper\".",
        ":/library/parallel_gripper.mstudio",
        "hand-grab"
    },
    {
        "Conveyor with End Sensor",
        "A 2 m belt at 0.3 m/s with a beam sensor PartAtEnd at its end; its speed\n"
        "expression stops the belt while a part is there.",
        ":/library/conveyor_end_sensor.mstudio",
        "chevrons-right"
    },
    {
        "Gantry (X/Z)",
        "A two-axis gantry: actuators X (0 to 1.1 m) and Z (lift, −0.5 to 0 m), a\n"
        "gripper pad and a zone sensor AtGripper under it.",
        ":/library/gantry.mstudio",
        "move-diagonal-2"
    },
    {
        "Turntable",
        "An indexing plate on a continuous revolute joint with actuator Table\n"
        "(90 °/s, ramped). Move it with Table.target + 90.",
        ":/library/turntable.mstudio",
        "disc-3"
    },
    {
        "Light Barrier",
        "Emitter and reflector posts 0.6 m apart with a beam sensor Beam between them\n"
        "that sees rigid bodies (parts).",
        ":/library/light_barrier.mstudio",
        "scan-line"
    },
    {
        "Part (box)",
        "A 0.12 m box with a rigid body (0.5 kg): it falls, rides conveyors and can be gripped.",
        ":/library/part_box.mstudio",
        "box"
    },
    {
        "Bin",
        "An open bin with a rigid body (5 kg) to drop parts into.",
        ":/library/bin.mstudio",
        "shopping-basket"
    },
    };
    return list;
}


const QList<HelpTopic>& helpTopics() {
    static const QList<HelpTopic> list = {
        {"start",       "Getting Started",        "book-open"},
        {"actuators",   "Joints & Actuators",     "cog"},
        {"assembly",    "Assembling Parts",       "puzzle"},
        {"poses",       "Poses",                  "camera"},
        {"kinematics",  "Robot Tools & IK",       "move-diagonal-2"},
        {"robots",      "Robot Builder & Analyzer", "bot"},
        {"humanoids",   "Humanoid Builder",       "person-standing"},
        {"sequences",   "Sequences & Operations", "list-ordered"},
        {"motions",     "Motions: Record, Train, Play", "film"},
        {"signals",     "Signals",                "toggle-right"},
        {"sensors",     "Sensors & Gripping",     "radio"},
        {"flow",        "Part Sources & Sinks",   "boxes"},
        {"expressions", "Expression Reference",   "code-xml"},
        {"recipes",     "Recipes",                "copy"},
        {"runtime",     "Running & Debugging",    "activity"},
        {"io",          "External I/O (Modbus)",  "network"},
        {"opcua",       "OPC UA Server",          "link"},
        {"api",         "Robot API (code)",       "square-terminal"},
        {"agents",      "AI Agents (MCP)",        "bot"},
        {"exchange",    "Import & Export",        "download"},
        {"shortcuts",   "Keyboard & Mouse",       "keyboard"},
    };
    return list;
}

QString helpSource(const QString& id) {
    initResources();
    QFile f(":/help/" + id + ".md");
    return f.open(QIODevice::ReadOnly) ? QString::fromUtf8(f.readAll()) : QString();
}

const Entry* findTemplate(const QString& nameOrId) {
    for (const Entry& e : templates())
        if (e.id() == nameOrId || e.name.compare(nameOrId, Qt::CaseInsensitive) == 0) return &e;
    return nullptr;
}

const Entry* findComponent(const QString& nameOrId) {
    for (const Entry& e : components())
        if (e.id() == nameOrId || e.name.compare(nameOrId, Qt::CaseInsensitive) == 0) return &e;
    return nullptr;
}

} // namespace catalog
