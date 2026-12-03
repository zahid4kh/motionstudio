#include "MainWindow.h"
#include "ui/TimelineBar.h"
#include "ui/ValueRecorder.h"
#include "ui/ModbusDialog.h"
#include "io/ModbusServer.h"
#include "io/OpcUaServer.h"
#include "ui/OpcUaDialog.h"
#include "ui/OpcUaClientPanel.h"
#include "io/ApiServer.h"
#include "ui/ApiServerDialog.h"
#include "scene/SceneMerge.h"
#include "io/RobotFormats.h"
#include "serialization/ProjectSerializer.h"
#include "import/StepImporter.h"
#include "import/StepBackend.h"
#include "ui/StepSupportDialog.h"
#ifdef MS_COMPONENTS
#include "io/ComponentManager.h"
#include "io/Ffmpeg.h"
#include "import/OcctComponent.h"
#endif
#include "ui/ImportProgressDialog.h"
#include "ui/TemplateDialog.h"
#include "ui/robot/RobotBuilderDialog.h"
#include "ui/robot/RobotAnalyzerDialog.h"
#include "ui/robot/HumanoidBuilderDialog.h"
#include "robot/HumanoidBuilder.h"
#include "robot/RobotBuilder.h"
#include "ui/HelpDialog.h"
#ifdef MS_MCP
#include "ui/McpPanel.h"
#include "src/AppHost.h"
#endif
#include "ui/Island.h"
#include "ui/Theme.h"
#include <QApplication>
#include <QMenuBar>
#include <QToolBar>
#include <QDockWidget>
#include <QStatusBar>
#include <QAction>
#include <QFileDialog>
#include <QMessageBox>
#include <QInputDialog>
#include <QKeySequence>
#include <QFileInfo>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QMimeData>
#include <QGuiApplication>
#include <QCursor>
#include <QUrl>
#include <QtConcurrent/QtConcurrentRun>
#include <QComboBox>
#include <QActionGroup>
#include <QHBoxLayout>
#include <QToolButton>
#include <QVBoxLayout>
#include <QSet>
#include <QSettings>
#include <QDialog>
#include <QDialogButtonBox>
#include <QRadioButton>
#include <QLabel>
#include <functional>

// ── Constructor ───────────────────────────────────────────────────────────────

MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent) {
    setWindowTitle("MotionStudio — New Project");
    resize(1440, 900);
    setAcceptDrops(true);
    setDockOptions(QMainWindow::AnimatedDocks | QMainWindow::AllowTabbedDocks);
    // The frame around the islands (docks + viewport); the top edge is the menu widget's
    setContentsMargins(8, 0, 8, 0);

    m_scene    = new SceneGraph(this);
    m_undo     = new UndoManager(m_scene, this);
    m_sim      = new SimulationEngine(m_scene, this);
    m_viewport = new Viewport(m_scene);

    // Viewport island, with the run timeline as a second island under it
    // while a simulation is active
    auto* central = new QWidget(this);
    auto* centralLayout = new QVBoxLayout(central);
    centralLayout->setContentsMargins(0, 0, 0, 0);
    centralLayout->setSpacing(8);
    centralLayout->addWidget(new Island(m_viewport, central), 1);
    m_timeline = new TimelineBar(m_sim, m_viewport, central);
    Island::decorate(m_timeline);
    centralLayout->addWidget(m_timeline);
    setCentralWidget(central);
    connect(m_timeline, &TimelineBar::statusMessage, this, &MainWindow::showStatus);
    m_valueRecorder = new ValueRecorder(m_scene, m_sim, this);
    connect(m_valueRecorder, &ValueRecorder::statusMessage, this, &MainWindow::showStatus);

    buildMenu();
    buildToolbar();
    buildDocks();
    buildViewMenu();
    buildToolsMenu();
    buildHelpMenu();
    buildStatusBar();

    // Dirty-tracking
    connect(m_scene, &SceneGraph::objectAdded,   this, &MainWindow::onSceneDirtied);
    connect(m_scene, &SceneGraph::objectRemoved, this, &MainWindow::onSceneDirtied);
    connect(m_scene, &SceneGraph::objectChanged, this, &MainWindow::onSceneDirtied);
    connect(m_scene, &SceneGraph::jointAdded,    this, &MainWindow::onSceneDirtied);
    connect(m_scene, &SceneGraph::motorAdded,    this, &MainWindow::onSceneDirtied);
    connect(m_scene, &SceneGraph::automationChanged, this, &MainWindow::onSceneDirtied);
    connect(m_scene, &SceneGraph::matesChanged, this, &MainWindow::onSceneDirtied);

    connect(m_undo, &UndoManager::historyChanged, this, &MainWindow::updateUndoActions);

    connect(m_sim, &SimulationEngine::stateChanged,  this, &MainWindow::onSimStateChanged);
    connect(m_sim, &SimulationEngine::activeChanged, this, &MainWindow::onSimActiveChanged);
    connect(m_sim, &SimulationEngine::startFailed,   this, &MainWindow::onSimStartFailed);
    connect(m_sim, &SimulationEngine::timeUpdated,   this, &MainWindow::onTimeUpdated);
    connect(m_sim, &SimulationEngine::stepped,       m_viewport, QOverload<>::of(&QWidget::update));
    connect(m_sim, &SimulationEngine::stepped,       this, &MainWindow::updateSimulationOverlay);

    m_statusTimer.setSingleShot(true);
    connect(&m_statusTimer, &QTimer::timeout, this, [this](){
        statusBar()->setProperty("tone", QString());
        Theme::repolish(statusBar());
        statusBar()->clearMessage();
    });
}

// ── Status helper ─────────────────────────────────────────────────────────────

void MainWindow::showStatus(const QString& msg, bool success) {
    statusBar()->setProperty("tone", success ? "success" : "error");
    Theme::repolish(statusBar());
    statusBar()->showMessage(msg);
    m_statusTimer.start(4000);
}

void MainWindow::updateTitle() {
    QString base = "MotionStudio";
    if(!m_currentFile.isEmpty())
        base += " — " + QFileInfo(m_currentFile).fileName();
    else
        base += " — New Project";
    if(m_dirty) base += "  •";
    setWindowTitle(base);
    if(m_api) m_api->setProjectPath(m_currentFile.isEmpty() ? QString() : QFileInfo(m_currentFile).absoluteFilePath());
}

void MainWindow::onSceneDirtied() {
    if(!m_dirty) { m_dirty = true; updateTitle(); }
}

// ── Menu ──────────────────────────────────────────────────────────────────────

void MainWindow::buildMenu() {
    m_menuBar = new QMenuBar;
    auto* file = m_menuBar->addMenu("&File");
    auto mkA = [&](QMenu* m, const QString& icon, const QString& txt, auto slot,
                   QKeySequence::StandardKey k = QKeySequence::UnknownKey){
        auto* a = new QAction(icon.isEmpty() ? QIcon() : Theme::icon(icon), txt, this);
        if(k != QKeySequence::UnknownKey) a->setShortcut(k);
        connect(a, &QAction::triggered, this, slot);
        m->addAction(a);
        return a;
    };
    mkA(file, "file-plus",       "&New Project",    &MainWindow::newProject,   QKeySequence::New);
    mkA(file, "folder-open",     "&Open Project…", &MainWindow::openProject,  QKeySequence::Open);
    {
        auto* recent = file->addMenu(Theme::icon("history"), "Open &Recent");
        connect(recent, &QMenu::aboutToShow, this, [this, recent]{ fillRecentMenu(recent); });
    }
    mkA(file, "layout-template", "Open &Template…",&MainWindow::openTemplate);
    {
        QAction* a = mkA(file, "package", "Insert &Component…", &MainWindow::insertComponent);
        a->setShortcut(QKeySequence("Ctrl+Shift+I"));
        a->setToolTip("Add a gripper, conveyor, gantry, sensor, part… from the library to this scene");
    }
    file->addSeparator();
    mkA(file, "file-input",      "&Import STEP…",  &MainWindow::importStep);
    mkA(file, "bot",             "Import &URDF / MJCF…", &MainWindow::importRobot);
    {
        auto* exp = file->addMenu(Theme::icon("download"), "E&xport");
        exp->addAction("&URDF (ROS)…", this, [this]{ exportRobot(false); });
        exp->addAction("&MJCF (MuJoCo)…", this, [this]{ exportRobot(true); });
    }
    file->addSeparator();
    mkA(file, "save",            "&Save",          &MainWindow::saveProject,  QKeySequence::Save);
    mkA(file, "save-all",        "Save &As…",      &MainWindow::saveProjectAs);
    file->addSeparator();
    {
        auto* q = new QAction(Theme::icon("log-out"), "&Quit", this);
        q->setShortcut(QKeySequence::Quit);
        connect(q, &QAction::triggered, qApp, &QApplication::quit);
        file->addAction(q);
    }

    auto* edit = m_menuBar->addMenu("&Edit");
    m_undoAction = new QAction(Theme::icon("undo-2"), "&Undo", this);
    m_undoAction->setShortcut(QKeySequence::Undo);
    m_undoAction->setToolTip("Undo  (Ctrl+Z)");
    m_undoAction->setEnabled(false);
    connect(m_undoAction, &QAction::triggered, m_undo, &UndoManager::undo);
    edit->addAction(m_undoAction);

    m_redoAction = new QAction(Theme::icon("redo-2"), "&Redo", this);
    m_redoAction->setShortcut(QKeySequence::Redo);
    m_redoAction->setToolTip("Redo  (Ctrl+Shift+Z)");
    m_redoAction->setEnabled(false);
    connect(m_redoAction, &QAction::triggered, m_undo, &UndoManager::redo);
    edit->addAction(m_redoAction);
    edit->addSeparator();
    {
        auto* dup = new QAction(Theme::icon("copy"), "&Duplicate", this);
        dup->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_D));
        connect(dup, &QAction::triggered, this, [this]{ duplicateObject(m_scene->selectedObjectId()); });
        edit->addAction(dup);
        addAction(dup);   // so Ctrl+D also works from floating panels
    }
    {
        auto* hide = new QAction(Theme::icon("eye-off"), "&Hide / Show", this);
        hide->setShortcut(QKeySequence(Qt::ALT | Qt::Key_V));
        hide->setToolTip("Hide the selected part, or show it again  (Alt+V)");
        connect(hide, &QAction::triggered, this, &MainWindow::toggleHiddenSelected);
        edit->addAction(hide);
        addAction(hide);
        auto* all = new QAction(Theme::icon("eye"), "Show &All Hidden", this);
        all->setShortcut(QKeySequence(Qt::ALT | Qt::SHIFT | Qt::Key_V));
        connect(all, &QAction::triggered, this, &MainWindow::showAllHidden);
        edit->addAction(all);
        addAction(all);
    }
    {
        auto* group = new QAction(Theme::icon("group"), "&Group", this);
        group->setShortcut(QKeySequence(Qt::CTRL | Qt::Key_G));
        group->setToolTip("Put the selected objects into a new group  (Ctrl+G)");
        connect(group, &QAction::triggered, this, [this]{
            groupObjects(m_hierarchy ? m_hierarchy->selectedIds() : std::vector<int>{});
        });
        edit->addAction(group);
        addAction(group);
    }

    // Menu bar on the frame, the toolbar island below it (filled by buildToolbar)
    auto* top = new QWidget;
    top->setObjectName("frame");
    auto* tv = new QVBoxLayout(top);
    tv->setContentsMargins(0, 2, 0, 8);
    tv->setSpacing(4);
    tv->addWidget(m_menuBar);
    m_toolHost = new QWidget;
    auto* th = new QHBoxLayout(m_toolHost);
    th->setContentsMargins(8, 6, 8, 6);
    th->setSpacing(6);
    tv->addWidget(new Island(m_toolHost));
    setMenuWidget(top);
}

void MainWindow::buildViewMenu() {
    auto* view = m_menuBar->addMenu("Vie&w");
    auto* themes = view->addMenu(Theme::icon("sun-moon"), "&Theme");
    auto* group = new QActionGroup(themes);
    const struct { const char* name; Theme::Mode mode; } modes[] = {
        {"&Dark",  Theme::Mode::Dark},
        {"&Light", Theme::Mode::Light},
    };
    for (const auto& m : modes) {
        QAction* a = themes->addAction(m.name, this, [mode = m.mode]{ Theme::setMode(mode); });
        a->setCheckable(true);
        a->setChecked(Theme::mode() == m.mode);
        group->addAction(a);
        connect(Theme::notifier(), &Theme::Notifier::changed, a, [a, mode = m.mode]{
            a->setChecked(Theme::mode() == mode);
        });
    }

    // Orthographic by default, as in CAD tools: Front / Top / Side are true 2D
    // views. An app-wide preference, remembered like the theme.
    auto* projections = view->addMenu(Theme::icon("box"), "&Projection");
    auto* projectionGroup = new QActionGroup(projections);
    m_projectionGroup = projectionGroup;
    const bool perspective = QSettings("MotionStudio", "MotionStudio")
                                 .value("viewport/projection").toString() == "perspective";
    m_viewport->setProjection(perspective ? Camera::Projection::Perspective : Camera::Projection::Orthographic);
    const struct { const char* name; const char* tip; Camera::Projection projection; const char* key; } projectionModes[] = {
        {"&Orthographic", "No foreshortening: sizes do not shrink with depth, so the Front, Top and Side "
                          "views are flat 2D views", Camera::Projection::Orthographic, "orthographic"},
        {"&Perspective",  "Farther things look smaller, as in a photo", Camera::Projection::Perspective, "perspective"},
    };
    for (const auto& m : projectionModes) {
        QAction* a = projections->addAction(m.name, this, [this, projection = m.projection, key = m.key]{
            m_viewport->setProjection(projection);
            QSettings("MotionStudio", "MotionStudio").setValue("viewport/projection", QString(key));
        });
        a->setToolTip(m.tip);
        a->setStatusTip(m.tip);
        a->setCheckable(true);
        a->setChecked(m_viewport->projection() == m.projection);
        a->setData(QString(m.key));
        projectionGroup->addAction(a);
    }
    projections->setToolTipsVisible(true);
    QAction* fit = view->addAction(Theme::icon("maximize"), "&Fit All", m_viewport, &Viewport::fitAll);
    fit->setShortcut(Qt::Key_F);
    fit->setShortcutContext(Qt::WidgetShortcut);   // the viewport handles F itself; shown here as a hint
    // Old drivers, remote desktop and virtual machines may lack OpenGL 3.3
    connect(m_viewport, &Viewport::glUnavailable, this, [this](const QString& info) {
        QMessageBox::warning(this, "OpenGL 3.3 Needed",
            "The 3D view needs OpenGL 3.3, which this graphics driver doesn't offer:\n" + info +
            "\n\nUpdate the graphics driver. Over Remote Desktop, start MotionStudio on the machine itself.");
    });

    view->addSeparator();
    const struct { QDockWidget* dock; const char* icon; } panels[] = {
        {m_hierarchyDock,  "list-tree"},
        {m_propertiesDock, "sliders-horizontal"},
        {m_automationDock, "workflow"},
    };
    for (const auto& p : panels) {
        QAction* a = p.dock->toggleViewAction();
        a->setIcon(Theme::icon(p.icon));
        a->setEnabled(true);   // Qt disables it for docks without DockWidgetClosable
        view->addAction(a);
    }
    for (auto [dock, key] : {std::pair{m_hierarchyDock, "Ctrl+1"}, std::pair{m_propertiesDock, "Ctrl+2"}}) {
        dock->toggleViewAction()->setShortcut(QKeySequence(key));
        dock->toggleViewAction()->setShortcutContext(Qt::ApplicationShortcut);
        addAction(dock->toggleViewAction());
    }
    m_automationDock->toggleViewAction()->setShortcut(QKeySequence("Ctrl+J"));
    m_automationDock->toggleViewAction()->setShortcutContext(Qt::ApplicationShortcut);
    addAction(m_automationDock->toggleViewAction());   // so Ctrl+J also works from floating panels
}

void MainWindow::buildToolsMenu() {
    auto* tools = m_menuBar->addMenu("&Tools");
    QAction* measure = tools->addAction(Theme::icon("ruler"), "&Measure");
    measure->setCheckable(true);
    measure->setShortcut(Qt::Key_M);
    measure->setToolTip("Click two points on parts for their distance and the angle between them (M; Esc ends)");
    connect(measure, &QAction::toggled, m_viewport, &Viewport::setMeasureMode);
    connect(m_viewport, &Viewport::measureModeChanged, measure, &QAction::setChecked);
    addAction(measure);
    m_assembleAction = tools->addAction(Theme::icon("puzzle"), "&Assemble");
    m_assembleAction->setCheckable(true);
    m_assembleAction->setShortcut(Qt::Key_A);
    m_assembleAction->setToolTip("Place parts by their geometry: flush faces, aligned axes, bolts in holes (A; Esc ends)");
    connect(m_assembleAction, &QAction::toggled, m_viewport, &Viewport::setAssembleMode);
    connect(m_viewport, &Viewport::assembleModeChanged, m_assembleAction, &QAction::setChecked);
    addAction(m_assembleAction);
    tools->addSeparator();
    {
        QAction* a = tools->addAction(Theme::icon("bot"), "&Robot Builder…", this, &MainWindow::openRobotBuilder);
        a->setShortcut(QKeySequence("Ctrl+Shift+R"));
        a->setToolTip("Build a SCARA, palletizer or 6-axis robot from a preset and your dimensions (Ctrl+Shift+R)");
        addAction(a);
        QAction* h = tools->addAction(Theme::icon("person-standing"), "&Humanoid Builder…", this, &MainWindow::openHumanoidBuilder);
        h->setShortcut(QKeySequence("Ctrl+Shift+U"));
        h->setToolTip("Build a humanoid from its body dimensions and the joints you choose (Ctrl+Shift+U)");
        addAction(h);
        tools->addAction(Theme::icon("gauge"), "Analy&ze Robot…", this, [this]{ openRobotAnalyzer(m_scene->selectedObjectId()); })
            ->setToolTip("Workspace, reach, DH parameters, dexterity and singularities of the selected robot");
    }
    tools->addAction(m_valueRecorder->action());
    tools->addSeparator();
    tools->addAction(Theme::icon("network"), "External &I/O (Modbus TCP)…", this, &MainWindow::openExternalIo);
    tools->addAction(Theme::icon("link"), "&OPC UA Server…", this, &MainWindow::openOpcUa)
        ->setToolTip("Let a PLC, an HMI or any OPC UA client read and write the model's signals");
    tools->addAction(Theme::icon("radio"), "OPC UA &Client", this, &MainWindow::openOpcUaClient)
        ->setToolTip("Connect to an OPC UA server (this app's or a PLC's), watch and write its values");
#ifdef MS_MCP
    tools->addAction(Theme::icon("bot"), "AI A&gents (MCP)", this, &MainWindow::openAgents)
        ->setToolTip("Let AI agents (Claude, Cursor, VS Code, Codex …) build, run and inspect models through MCP");
#endif
    tools->addAction(Theme::icon("square-terminal"), "Robot &API (Python, C++, Kotlin)…", this, &MainWindow::openRobotApi)
        ->setToolTip("Control robots and stations from your own programs");
    tools->addSeparator();
    tools->addAction(Theme::icon("package"), "&STEP Import Support…", this, &MainWindow::openStepSupport)
        ->setToolTip("Install OpenCASCADE, which STEP import needs, or see where it comes from");
}

// Tools › AI Agents: a dock on the right, made the first time
void MainWindow::openAgents() {
#ifdef MS_MCP
    if (!m_agentsDock) {
        auto* panel = new McpPanel(static_cast<mcp::AppHost*>(m_mcpHost), m_api, this);
        connect(panel, &McpPanel::statusChanged, this, &MainWindow::updateMcpLabel);
        m_agentsDock = makeDock("AI Agents", "bot", panel, Qt::RightDockWidgetArea);
        m_agentsDock->setObjectName("agentsDock");
        m_agentsDock->setMinimumWidth(320);
        if (m_propertiesDock->isHidden()) resizeDocks({m_agentsDock}, {400}, Qt::Horizontal);
    }
    m_agentsDock->show();
    m_agentsDock->raise();
#endif
}

void MainWindow::updateMcpLabel() {
#ifdef MS_MCP
    auto* host = static_cast<mcp::AppHost*>(m_mcpHost);
    if (!host || !host->isListening()) { if (m_mcpLabel) m_mcpLabel->hide(); return; }
    const int n = host->sessionCount();
    m_mcpLabel->setText(n ? QString("MCP :%1 · %2 agent%3").arg(host->port()).arg(n).arg(n == 1 ? "" : "s")
                          : QString("MCP :%1").arg(host->port()));
    m_mcpLabel->show();
#endif
}

void MainWindow::openStepSupport() {
    StepSupportDialog dlg(m_components, this);
    dlg.exec();
}

void MainWindow::openRobotBuilder() {
    if(m_sim->isActive()){ showStatus("Reset the simulation to add a robot", false); return; }
    RobotBuilderDialog dlg(this);
    if(dlg.exec() != QDialog::Accepted) return;
    const robot::Spec spec = dlg.spec();
    SceneGraph built;
    const robot::Built b = robot::build(built, spec);
    QStringList extras;
    for(auto& [id, sg] : built.allSignals()) extras << sg.name;
    const std::vector<int> roots = mergeScene(*m_scene, built);
    if(roots.empty()) return;
    // Stand it on the floor under the centre of the view
    const QVector3D at = m_viewport->camera().target();
    if(SceneObject* o = m_scene->getObject(roots.front())){
        o->transform.position += QVector3D(at.x(), 0, at.z());
        emit m_scene->objectChanged(roots.front());
    }
    m_scene->selectObject(roots.front());
    showStatus(QString("Built %1: %2 axes, %3%4 — jog it in Automation › Actuators & Poses (Ctrl+J)")
                   .arg(spec.name).arg(b.joints.size()).arg(robot::toolDef(spec.tool).name)
                   .arg(extras.isEmpty() ? QString() : " (" + extras.join(", ") + ")"));
}

void MainWindow::openHumanoidBuilder() {
    if(m_sim->isActive()){ showStatus("Reset the simulation to add a humanoid", false); return; }
    HumanoidBuilderDialog dlg(this);
    if(dlg.exec() != QDialog::Accepted) return;
    const humanoid::Spec spec = dlg.spec();
    SceneGraph built;
    const humanoid::Built b = humanoid::build(built, spec);
    const std::vector<int> roots = mergeScene(*m_scene, built);
    if(roots.empty()) return;
    const QVector3D at = m_viewport->camera().target();
    if(SceneObject* o = m_scene->getObject(roots.front())){
        o->transform.position += QVector3D(at.x(), 0, at.z());
        emit m_scene->objectChanged(roots.front());
    }
    m_scene->selectObject(roots.front());
    showStatus(QString("Built %1: %2 actuators, %3 poses%4 — jog it in Automation › Actuators & Poses (Ctrl+J)")
                   .arg(spec.name).arg(b.motors.size()).arg(b.poses.size())
                   .arg(b.sequence >= 0 ? QString(", a demo sequence that runs on Play") : QString()));
}

void MainWindow::openRobotAnalyzer(int objectId) {
    if(!m_robotAnalyzer) m_robotAnalyzer = new RobotAnalyzerDialog(m_scene, this);
    if(!m_robotAnalyzer->analyzeObject(objectId)){
        showStatus("No robot to analyse: select a robot (or its TCP), or build one with Tools › Robot Builder", false);
        return;
    }
    m_robotAnalyzer->show();
    m_robotAnalyzer->raise();
    m_robotAnalyzer->activateWindow();
}

void MainWindow::openExternalIo() {
    ModbusDialog dlg(m_scene, m_modbus, this);
    dlg.exec();
    updateModbusLabel();
}

void MainWindow::updateModbusLabel() {
    if (!m_modbus->isListening()) { m_modbusLabel->hide(); return; }
    m_modbusLabel->setText(QString("Modbus :%1 · %2 client%3").arg(m_modbus->port())
                               .arg(m_modbus->clientCount()).arg(m_modbus->clientCount() == 1 ? "" : "s"));
    m_modbusLabel->show();
}

void MainWindow::openOpcUa() {
    OpcUaDialog dlg(m_scene, m_opcua, this);
    dlg.exec();
    updateOpcUaLabel();
}

// The OPC UA Client panel, made the first time it is opened: a dock on the
// right (collapsible, floatable like the others)
void MainWindow::openOpcUaClient() {
    if (!m_opcuaClientDock) {
        auto* panel = new OpcUaClientPanel(m_opcua, this);
        m_opcuaClientDock = makeDock("OPC UA Client", "radio", panel, Qt::RightDockWidgetArea);
        m_opcuaClientDock->setObjectName("opcuaClientDock");
        m_opcuaClientDock->setMinimumWidth(300);
        if (m_propertiesDock->isHidden()) resizeDocks({m_opcuaClientDock}, {380}, Qt::Horizontal);
        else QTimer::singleShot(0, this, [this] {   // most of the height: it holds two lists
            const int h = m_propertiesDock->height() + m_opcuaClientDock->height();
            resizeDocks({m_propertiesDock, m_opcuaClientDock}, {h * 35 / 100, h * 65 / 100}, Qt::Vertical);
        });
    }
    m_opcuaClientDock->show();
    m_opcuaClientDock->raise();
}

void MainWindow::updateOpcUaLabel() {
    if (!m_opcua->isListening()) { m_opcuaLabel->hide(); return; }
    const int n = m_opcua->sessionCount();
    m_opcuaLabel->setText(n ? QString("OPC UA :%1 · %2 session%3").arg(m_opcua->port()).arg(n).arg(n == 1 ? "" : "s")
                            : QString("OPC UA :%1").arg(m_opcua->port()));
    m_opcuaLabel->show();
}

void MainWindow::openRobotApi() {
    ApiServerDialog dlg(m_scene, m_api, this);
    dlg.exec();
    updateApiLabel();
}

void MainWindow::updateApiLabel() {
    if (!m_api->isListening()) { m_apiLabel->hide(); return; }
    const int n = m_api->clientCount();
    m_apiLabel->setText(n ? QString("API :%1 · %2 program%3").arg(m_api->port()).arg(n).arg(n == 1 ? "" : "s")
                          : QString("API :%1").arg(m_api->port()));
    m_apiLabel->show();
}

void MainWindow::buildHelpMenu() {
    auto* help = m_menuBar->addMenu("&Help");
    const struct { const char* icon; const char* text; const char* topic; } topics[] = {
        {"book-open",    "&Getting Started",           "start"},
        {"puzzle",       "&Assembling Parts",          "assembly"},
        {"cog",          "&Joints && Actuators",       "actuators"},
        {"list-ordered", "&Sequences && Operations",   "sequences"},
        {"code-xml",     "&Expression Reference",      "expressions"},
        {"copy",         "&Recipes (copy && paste)",   "recipes"},
        {"radio",        "Sensors && &Gripping",       "sensors"},
        {"move-diagonal-2", "Robot &Tools && IK",      "kinematics"},
        {"bot",          "Robot &Builder && Analyzer", "robots"},
        {"activity",     "Running && &Debugging",      "runtime"},
        {"network",      "External &I/O (Modbus)",     "io"},
        {"link",         "&OPC UA Server",             "opcua"},
        {"square-terminal", "Robot &API (code)",       "api"},
        {"download",     "&Import && Export",          "exchange"},
        {"keyboard",     "&Keyboard && Mouse",         "shortcuts"},
    };
    for (const auto& t : topics) {
        QAction* a = help->addAction(Theme::icon(t.icon), t.text, this,
                                     [this, topic = QString(t.topic)]{ HelpDialog::showTopic(topic, this); });
        if (QString(t.topic) == "start") {
            a->setShortcut(QKeySequence::HelpContents);
            a->setShortcutContext(Qt::ApplicationShortcut);
            addAction(a);   // so F1 also works from floating panels
        }
    }
    help->addSeparator();
    help->addAction(Theme::icon("info"), "&About MotionStudio", this, [this]{
        QMessageBox::about(this, "About MotionStudio",
            QString("<b>MotionStudio %1</b><p>Build, automate and simulate machines: joints, actuators, "
                    "poses, PLC-style sequences and MuJoCo physics.</p><p>Graphics: %2</p>"
                    "<p>STEP import: %3 (Tools › STEP Import Support)</p>")
                .arg(QApplication::applicationVersion(),
                     (m_viewport->glInfo().isEmpty() ? QString("not started yet") : m_viewport->glInfo()).toHtmlEscaped(),
                     [] {
                         const StepBackend::Status s = StepBackend::status();
                         switch(s.state){
                         case StepBackend::State::Ready:   return "OpenCASCADE " + s.occtVersion;
                         case StepBackend::State::BuiltIn: return "built in, OpenCASCADE " + s.occtVersion;
                         case StepBackend::State::NoPlugin: return QString("not available in this build");
                         default: return QString("OpenCASCADE isn't installed");
                         }
                     }().toHtmlEscaped()));
    });
}

// ── Toolbar ───────────────────────────────────────────────────────────────────

static QAction* mkBtn(QToolBar* tb, const QString& icon, const QString& text, const QString& tip) {
    auto* a = tb->addAction(Theme::icon(icon), text);
    a->setToolTip(tip);
    return a;
}

void MainWindow::buildToolbar() {
    auto mkBar = [this](const QString& name) {
        auto* tb = new QToolBar(name, m_toolHost);
        tb->setMovable(false);
        tb->setIconSize(QSize(18, 18));
        tb->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
        m_toolHost->layout()->addWidget(tb);
        return tb;
    };
    auto* tb = mkBar("Main");
    tb->setObjectName("mainToolbar");

    // ── File ──
    connect(mkBtn(tb, "file-plus",   "New",  "New project  (Ctrl+N)"),  &QAction::triggered, this, &MainWindow::newProject);
    connect(mkBtn(tb, "folder-open", "Open", "Open project  (Ctrl+O)"), &QAction::triggered, this, &MainWindow::openProject);
    connect(mkBtn(tb, "save",        "Save", "Save project  (Ctrl+S)"), &QAction::triggered, this, &MainWindow::saveProject);
    tb->addSeparator();
    tb->addAction(m_undoAction);
    tb->addAction(m_redoAction);
    tb->addSeparator();

    // ── Add primitives ──
    connect(mkBtn(tb, "box",             "Cube",     "Add Cube\nAdded as child of selection"),     &QAction::triggered, this, [this]{ addObject(PrimitiveType::Cube);     });
    connect(mkBtn(tb, "cylinder",        "Cylinder", "Add Cylinder\nAdded as child of selection"), &QAction::triggered, this, [this]{ addObject(PrimitiveType::Cylinder); });
    connect(mkBtn(tb, "globe",           "Sphere",   "Add Sphere\nAdded as child of selection"),   &QAction::triggered, this, [this]{ addObject(PrimitiveType::Sphere);   });
    connect(mkBtn(tb, "pill",            "Capsule",  "Add Capsule\nAdded as child of selection"),  &QAction::triggered, this, [this]{ addObject(PrimitiveType::Capsule);  });
    connect(mkBtn(tb, "shopping-basket", "Basket",   "Add Basket\nOpen-top container — add as root to drop objects into"), &QAction::triggered, this, [this]{ addObject(PrimitiveType::Basket);  });
    tb->addSeparator();

    // ── Assembly ──
    connect(mkBtn(tb, "rotate-3d", "Joint",    "Add Revolute joint\nObject must have a parent"), &QAction::triggered, this, &MainWindow::addJointToSelected);
    connect(mkBtn(tb, "cog",       "Actuator", "Add an actuator to the selected part's joint\nso automation logic can drive it"),  &QAction::triggered, this, &MainWindow::addMotorToSelected);
    connect(mkBtn(tb, "trash-2",   "Delete",   "Delete selected  (Del)"),                        &QAction::triggered, this, &MainWindow::deleteSelected);
    tb->addSeparator();
    connect(mkBtn(tb, "bot",       "Robot",    "Robot Builder  (Ctrl+Shift+R)\nBuild a SCARA, palletizer or 6-axis robot from a preset and your dimensions"),
            &QAction::triggered, this, &MainWindow::openRobotBuilder);
    connect(mkBtn(tb, "person-standing", "Humanoid", "Humanoid Builder  (Ctrl+Shift+U)\nBuild a humanoid from its body dimensions and the joints you choose"),
            &QAction::triggered, this, &MainWindow::openHumanoidBuilder);

    static_cast<QHBoxLayout*>(m_toolHost->layout())->addStretch(1);

    // ── Simulation ──
    auto* sim = mkBar("Simulation");
    auto* playA  = mkBtn(sim, "play",          "Play",  "Run the automation logic  (Space)");
    auto* pauseA = mkBtn(sim, "pause",         "Pause", "Pause  (Space)");
    auto* stepA  = mkBtn(sim, "step-forward",  "Step",  "Run exactly one scan (16 ms), then pause  (F10)");
    auto* resetA = mkBtn(sim, "rotate-ccw",    "Reset", "Stop and restore the scene to how it was before Play");
    playA->setIcon(Theme::icon("play", Theme::Tint::OnAccent));
    if (QWidget* w = sim->widgetForAction(playA)) w->setObjectName("primaryTool");
    stepA->setShortcut(Qt::Key_F10);
    connect(playA,  &QAction::triggered, m_sim, &SimulationEngine::play);
    connect(pauseA, &QAction::triggered, m_sim, &SimulationEngine::pause);
    connect(stepA,  &QAction::triggered, m_sim, &SimulationEngine::step);
    connect(resetA, &QAction::triggered, m_sim, &SimulationEngine::reset);
    sim->addAction(m_valueRecorder->action());

    // Speed and time, captioned like the text-under-icon buttons
    auto captioned = [](QWidget* w, const QString& caption) {
        auto* box = new QWidget;
        auto* v = new QVBoxLayout(box);
        v->setContentsMargins(4, 0, 4, 0);
        v->setSpacing(1);
        v->addWidget(w, 0, Qt::AlignHCenter);
        auto* l = new QLabel(caption);
        l->setObjectName("hint");
        v->addWidget(l, 0, Qt::AlignHCenter);
        return box;
    };
    auto* speed = new QComboBox;
    speed->addItems({"0.25×", "0.5×", "1×", "2×", "4×"});
    speed->setCurrentIndex(2);
    speed->setToolTip("Playback speed (scan results are identical at any speed)");
    connect(speed, &QComboBox::currentIndexChanged, this, [this](int i){
        static const double f[] = {0.25, 0.5, 1.0, 2.0, 4.0};
        m_sim->setSpeedFactor(f[i]);
    });
    sim->addSeparator();
    sim->addWidget(captioned(speed, "Speed"));

    m_timeLabel = new QLabel("t = 0.000 s");
    m_timeLabel->setObjectName("timeChip");
    m_timeLabel->setToolTip("Simulation time");
    sim->addWidget(captioned(m_timeLabel, "Time"));
    sim->addSeparator();

    auto* themeA = mkBtn(sim, "sun-moon", "Theme", "Switch between the dark and light theme");
    connect(themeA, &QAction::triggered, this, []{ Theme::toggle(); });

    connect(m_sim, &SimulationEngine::stateChanged, [playA, pauseA](bool running){
        playA->setEnabled(!running);
        pauseA->setEnabled(running);
    });
    pauseA->setEnabled(false);

    // Spacebar shortcut for play/pause toggle
    auto* spaceShortcut = new QAction(this);
    spaceShortcut->setShortcut(Qt::Key_Space);
    connect(spaceShortcut, &QAction::triggered, this, [this](){
        m_sim->isRunning() ? m_sim->pause() : m_sim->play();
    });
    addAction(spaceShortcut);

    // Delete key shortcut
    auto* delShortcut = new QAction(this);
    delShortcut->setShortcut(Qt::Key_Delete);
    connect(delShortcut, &QAction::triggered, this, &MainWindow::deleteSelected);
    addAction(delShortcut);
}

// ── Docks ─────────────────────────────────────────────────────────────────────

// A dock drawn as one island: an icon + title header (still the drag handle, so
// the dock stays movable; double-click or the button floats it) above the content.
QDockWidget* MainWindow::makeDock(const QString& title, const QString& icon, QWidget* content,
                                  Qt::DockWidgetArea area, QWidget* headerTools) {
    auto* d = new QDockWidget(title, this);
    d->setFeatures(QDockWidget::DockWidgetMovable | QDockWidget::DockWidgetFloatable);
    d->setMinimumWidth(200);

    auto* header = new QWidget;
    header->setObjectName("islandHeader");
    header->setAttribute(Qt::WA_StyledBackground);
    auto* h = new QHBoxLayout(header);
    h->setContentsMargins(12, 8, 8, 4);
    h->setSpacing(8);
    auto* ic = new QLabel;
    Theme::setLabelIcon(ic, icon, 15, Theme::Tint::Muted);
    auto* tl = new QLabel(title.toUpper());
    tl->setObjectName("islandTitle");
    h->addWidget(ic);
    h->addWidget(tl);
    h->addStretch();
    if (headerTools) h->addWidget(headerTools);
    auto* floatBtn = new QToolButton;
    floatBtn->setObjectName("islandButton");
    floatBtn->setIcon(Theme::icon("picture-in-picture-2", Theme::Tint::Muted));
    floatBtn->setIconSize(QSize(14, 14));
    floatBtn->setToolTip("Float / dock this panel");
    connect(floatBtn, &QToolButton::clicked, d, [d]{ d->setFloating(!d->isFloating()); });
    h->addWidget(floatBtn);
    // Collapse: hides the panel; the viewport's corner button (or the View
    // menu) brings it back
    auto* hideBtn = new QToolButton;
    hideBtn->setObjectName("islandButton");
    hideBtn->setIcon(Theme::icon(area == Qt::LeftDockWidgetArea ? "panel-left-close"
                                 : area == Qt::RightDockWidgetArea ? "panel-right-close" : "panel-bottom-close",
                                 Theme::Tint::Muted));
    hideBtn->setIconSize(QSize(14, 14));
    hideBtn->setToolTip("Collapse this panel");
    connect(hideBtn, &QToolButton::clicked, d, &QDockWidget::hide);
    h->addWidget(hideBtn);
    d->setTitleBarWidget(header);

    auto* body = new QWidget;
    body->setObjectName("island");
    body->setAttribute(Qt::WA_StyledBackground);
    auto* bl = new QVBoxLayout(body);
    bl->setContentsMargins(0, 0, 0, 4);
    bl->addWidget(content);
    d->setWidget(body);

    Island::decorate(d);
    addDockWidget(area, d);
    return d;
}

void MainWindow::buildDocks() {
    m_hierarchy  = new HierarchyPanel(m_scene, this);
    connect(m_hierarchy, &HierarchyPanel::duplicateRequested, this, &MainWindow::duplicateObject);
    connect(m_hierarchy, &HierarchyPanel::toggleHiddenRequested, this, &MainWindow::toggleHiddenSelected);
    connect(m_hierarchy, &HierarchyPanel::groupRequested, this, &MainWindow::groupObjects);
    connect(m_hierarchy, &HierarchyPanel::moveRequested, this, &MainWindow::moveObjects);
    m_properties = new PropertiesPanel(m_scene, this);

    m_hierarchyDock  = makeDock("Hierarchy",  "list-tree", m_hierarchy, Qt::LeftDockWidgetArea);
    m_hierarchyDock->setObjectName("hierarchyDock");
    m_propertiesDock = makeDock("Properties", "sliders-horizontal", m_properties, Qt::RightDockWidgetArea,
                                m_properties->unitCombo());
    m_propertiesDock->setObjectName("propertiesDock");
    // Initial panel sizes, once the window has its real size
    QTimer::singleShot(0, this, [this]{
        resizeDocks({m_hierarchyDock, m_propertiesDock}, {250, 390}, Qt::Horizontal);
    });

    m_automation = new AutomationPanel(m_scene, m_sim, this);
    m_automationDock = makeDock("Automation", "workflow", m_automation, Qt::BottomDockWidgetArea);
    m_automationDock->setObjectName("automationDock");
    m_automationDock->setMinimumHeight(200);
    // Hidden by default (View › Automation or Ctrl+J). It is only a view onto
    // the engine, so hiding it never touches a running simulation.
    m_automationDock->hide();
    connect(m_automationDock, &QDockWidget::visibilityChanged, this, [this, sized = false](bool visible) mutable {
        if (!visible || sized || m_automationDock->isFloating()) return;
        sized = true;
        QTimer::singleShot(0, this, [this]{ resizeDocks({m_automationDock}, {320}, Qt::Vertical); });
    });
    connect(m_automation, &AutomationPanel::statusMessage, this, &MainWindow::showStatus);
    m_automation->setRecordAction(m_valueRecorder->action());
    // A Walk operation's route: drawn on the floor, its points picked there
    connect(m_automation, &AutomationPanel::routeChanged, m_viewport, &Viewport::setRoute);
    connect(m_automation, &AutomationPanel::floorPickRequested, this, [this](bool on) {
        if (on) m_viewport->beginFloorPick("Click the floor to add a point to the walk  ·  Enter or Esc ends");
        else m_viewport->endFloorPick();
    });
    connect(m_viewport, &Viewport::floorPointPicked, m_automation, &AutomationPanel::addRoutePoint);
    connect(m_viewport, &Viewport::floorPickEnded, m_automation, &AutomationPanel::floorPickEnded);
    connect(m_valueRecorder, &ValueRecorder::motionRecorded, this, [this](int id) {
        if (m_automationDock->isVisible()) m_automation->showMotion(id);
    });
    connect(m_automation, &AutomationPanel::externalIoRequested, this, &MainWindow::openExternalIo);
    connect(m_hierarchy, &HierarchyPanel::analyzeRobotRequested, this, &MainWindow::openRobotAnalyzer);
    connect(m_hierarchy, &HierarchyPanel::addSensorRequested, this, [this](int objectId){
        if (m_sim->isActive()) { showStatus("Reset the simulation to add a sensor", false); return; }
        m_automationDock->show();
        m_automationDock->raise();
        m_automation->addSensorOn(objectId);
    });
    connect(m_hierarchy, &HierarchyPanel::addSourceRequested, this, [this](int objectId){
        if (m_sim->isActive()) { showStatus("Reset the simulation to add a source", false); return; }
        m_automationDock->show();
        m_automationDock->raise();
        m_automation->addSourceFor(objectId);
    });
    connect(m_hierarchy, &HierarchyPanel::addSinkRequested, this, [this](int objectId){
        if (m_sim->isActive()) { showStatus("Reset the simulation to add a sink", false); return; }
        m_automationDock->show();
        m_automationDock->raise();
        m_automation->addSinkOn(objectId);
    });
    connect(m_properties, &PropertiesPanel::openActuatorRequested, this, [this](int jointId){
        m_automationDock->show();
        m_automationDock->raise();
        m_automation->showActuatorForJoint(jointId);
    });

    connect(m_viewport, &Viewport::keyPointSelected,
            m_properties, &PropertiesPanel::showPointCoords);

    connect(m_properties, &PropertiesPanel::pickAxisRequested, this, [this]{
        int id = m_scene->selectedObjectId();
        if (id != -1) m_viewport->beginAxisPick(id);
    });
    connect(m_viewport, &Viewport::axisPicked, this,
            [this](int objectId, const QVector3D& localAxis, const QVector3D& localPivot, bool setPivot){
        Joint* j = m_scene->jointForChild(objectId);
        if (!j) return;
        j->axis = localAxis;
        if (setPivot) j->pivot = localPivot;
        emit m_scene->objectChanged(objectId);
    });

    buildPanelToggles();
}

// Expand / collapse buttons for the panels in the viewport's top corners
// (Hierarchy left; Automation and Properties right), so a collapsed panel is
// one click away. Hierarchy and Properties remember whether they were open.
void MainWindow::buildPanelToggles() {
    const struct { QDockWidget* dock; const char* name; const char* key; const char* shortcut; } panels[] = {
        {m_hierarchyDock,  "Hierarchy",  "hierarchy",  "Ctrl+1"},
        {m_automationDock, "Automation", "",           "Ctrl+J"},
        {m_propertiesDock, "Properties", "properties", "Ctrl+2"},
    };
    QWidget* left = nullptr;
    std::vector<QWidget*> right;
    for (const auto& p : panels) {
        QDockWidget* dock = p.dock;
        const QString base = dock == m_hierarchyDock ? "panel-left" : dock == m_propertiesDock ? "panel-right" : "panel-bottom";
        auto* b = new QPushButton;
        b->setObjectName("viewButton");
        b->setFixedSize(30, 26);
        b->setIconSize(QSize(16, 16));
        b->setCursor(Qt::PointingHandCursor);
        const QString name = p.name, shortcut = p.shortcut;
        // `open` from the action: toggled() comes before the dock changes
        auto update = [b, base, name, shortcut](bool open) {
            b->setIcon(Theme::icon(base + (open ? "-close" : "-open")));
            b->setToolTip(QString("%1 %2  (%3)").arg(open ? "Collapse" : "Expand", name, shortcut));
        };
        connect(b, &QPushButton::clicked, dock, [dock] {
            dock->setVisible(dock->isHidden());
            if (!dock->isHidden()) dock->raise();
        });
        connect(dock->toggleViewAction(), &QAction::toggled, b, update);
        connect(Theme::notifier(), &Theme::Notifier::changed, b, [update, dock] { update(!dock->isHidden()); });
        if (*p.key) {
            const QString key = QString("ui/panels/") + p.key;
            if (!QSettings("MotionStudio", "MotionStudio").value(key, true).toBool()) dock->hide();
            connect(dock->toggleViewAction(), &QAction::toggled, this, [this, key](bool open) {
                // Closing the window hides the docks too (seen with Qt 6.11 on
                // Windows): that is no choice to remember
                if (!isVisible()) return;
                QSettings("MotionStudio", "MotionStudio").setValue(key, open);
            });
        }
        update(!dock->isHidden());
        if (dock == m_hierarchyDock) left = b; else right.push_back(b);
    }
    m_viewport->setEdgeButtons(left, right);
}

// ── Status bar ────────────────────────────────────────────────────────────────

void MainWindow::buildStatusBar() {
    statusBar()->setSizeGripEnabled(false);
    m_modbusLabel = new QLabel;
    m_modbusLabel->setToolTip("The Modbus TCP server is running (Tools › External I/O)");
    m_modbusLabel->hide();
    statusBar()->addPermanentWidget(m_modbusLabel);
    m_modbus = new ModbusServer(m_scene, m_sim, this);
    connect(m_modbus, &ModbusServer::clientsChanged, this, &MainWindow::updateModbusLabel);
    ModbusDialog::restore(m_modbus);
    updateModbusLabel();
    m_opcuaLabel = new QLabel;
    m_opcuaLabel->setToolTip("The OPC UA server is running (Tools › OPC UA Server)");
    m_opcuaLabel->hide();
    statusBar()->addPermanentWidget(m_opcuaLabel);
    m_opcua = new OpcUaServer(m_scene, m_sim, this);
    connect(m_opcua, &OpcUaServer::sessionsChanged, this, &MainWindow::updateOpcUaLabel);
    OpcUaDialog::restore(m_opcua);
    updateOpcUaLabel();
    m_apiLabel = new QLabel;
    m_apiLabel->setToolTip("Programs can control the model through the robot API (Tools › Robot API)");
    m_apiLabel->hide();
    statusBar()->addPermanentWidget(m_apiLabel);
#ifdef MS_COMPONENTS
    // Before anything loads STEP import: finish a removal the last run scheduled
    m_components = new ComponentManager(this);
    m_components->add(occtcomponent::make());
    m_components->removePending();
    {
        const QString mirror = QSettings("MotionStudio", "MotionStudio").value("occt/downloadUrl").toString();
        if (!mirror.isEmpty()) m_components->setUrlOverride(occtcomponent::kId, mirror);
    }
    m_components->add(ffmpeg::component());
    {
        const QString mirror = QSettings("MotionStudio", "MotionStudio").value("ffmpeg/downloadUrl").toString();
        if (!mirror.isEmpty()) m_components->setUrlOverride(ffmpeg::kId, mirror);
    }
    m_timeline->setComponents(m_components);
#endif
    m_api = new ApiServer(m_scene, m_sim, this);
    m_api->setAppWindow(true);
    m_api->setModbus(m_modbus);
    m_api->setOpcUa(m_opcua);
    connect(m_api, &ApiServer::ioChanged, this, [this] { updateModbusLabel(); updateOpcUaLabel(); });
    connect(m_api, &ApiServer::clientsChanged, this, &MainWindow::updateApiLabel);
    connect(m_api, &ApiServer::statusMessage, this, [this](const QString& text){ showStatus(text); });
    registerApiMethods();
#ifdef MS_MCP
    m_mcpLabel = new QLabel;
    m_mcpLabel->setToolTip("AI agents can connect to this app over MCP (Tools › AI Agents)");
    m_mcpLabel->hide();
    statusBar()->addPermanentWidget(m_mcpLabel);
    auto* host = new mcp::AppHost(m_api, this);
    m_mcpHost = host;
    McpPanel::restore(host);
    connect(host, &mcp::AppHost::sessionsChanged, this, &MainWindow::updateMcpLabel);
    connect(host, &mcp::AppHost::sessionStarted, this, [this](const QString& name) {
        showStatus(QString("An AI agent connected%1").arg(name.isEmpty() ? QString() : " (" + name + ")"));
    });
    updateMcpLabel();
#endif
    // Programs that build scenes: they never throw away unsaved work unasked
    m_api->setUnsavedCheck([this]{ return m_dirty; });
    connect(m_api, &ApiServer::projectReplaced, this, [this](const QString& path){
        m_currentFile = path;
        if(!path.isEmpty()) rememberRecentFile(path);
        m_dirty = false;
        updateTitle();
        m_undo->reset();
        m_viewport->fitAll();
        showStatus(path.isEmpty() ? QString("A program started a new scene") : "A program opened " + QFileInfo(path).fileName());
    });
    connect(m_api, &ApiServer::projectSaved, this, [this](const QString& path){
        m_currentFile = path;
        rememberRecentFile(path);
        m_dirty = false;
        updateTitle();
        showStatus("A program saved " + QFileInfo(path).fileName());
    });
    connect(m_api, &ApiServer::imported, this, [this](int rootId){
        m_viewport->fitAll();
        if(const SceneObject* o = m_scene->getObject(rootId)) showStatus("A program imported " + o->name);
    });
    ApiServerDialog::restore(m_api);
    updateApiLabel();
    statusBar()->showMessage("Ready — open a project or add objects to get started");
}

// ── File actions ──────────────────────────────────────────────────────────────

void MainWindow::newProject() {
    if(m_dirty && QMessageBox::question(this, "New Project",
        "You have unsaved changes. Discard and start fresh?",
        QMessageBox::Yes | QMessageBox::No) != QMessageBox::Yes) return;
    m_sim->reset();
    m_scene->clear();
    m_currentFile.clear();
    m_dirty = false;
    updateTitle();
    m_undo->reset();
    showStatus("New project created");
}

void MainWindow::openProject() {
    if(m_dirty && QMessageBox::question(this, "Open Project",
        "You have unsaved changes. Discard and open another project?",
        QMessageBox::Yes | QMessageBox::No) != QMessageBox::Yes) return;

    QString path = QFileDialog::getOpenFileName(this, "Open Project", {},
        "MotionStudio Project (*.mstudio);;JSON Files (*.json);;All Files (*)");
    if(path.isEmpty()) return;
    openFile(path);
}

bool MainWindow::openFile(const QString& path) {
    m_sim->reset();
    if(ProjectSerializer::load(*m_scene, path)){
        m_currentFile = path;
        rememberRecentFile(path);
        m_dirty = false;
        updateTitle();
        m_undo->reset();
        m_viewport->fitAll();
        showStatus("Opened: " + QFileInfo(path).fileName());
        return true;
    }
    QMessageBox::critical(this, "Load Failed",
        "Could not load project from:\n" + path +
        "\n\nThe file may be corrupt or incompatible.");
    showStatus("Failed to open project", false);
    return false;
}

void MainWindow::openTemplate() {
    if(m_dirty && QMessageBox::question(this, "Open Template",
        "You have unsaved changes. Discard and load a template?",
        QMessageBox::Yes | QMessageBox::No) != QMessageBox::Yes) return;

    TemplateDialog dlg(this);
    if(dlg.exec() != QDialog::Accepted) return;

    QString path = dlg.selectedPath();
    if(path.isEmpty()) return;

    m_sim->reset();
    if(ProjectSerializer::load(*m_scene, path)){
        m_currentFile.clear();
        m_dirty = false;
        updateTitle();
        m_undo->reset();
        m_viewport->fitAll();
        showStatus("Template loaded — open the Automation panel (Ctrl+J) to see its logic, then press Play");
    } else {
        showStatus("Failed to load template", false);
    }
}

void MainWindow::importRobot() {
    if(m_sim->isActive()){ showStatus("Reset the simulation to import", false); return; }
    const QString path = QFileDialog::getOpenFileName(this, "Import URDF or MJCF", {},
        "Robot descriptions (*.urdf *.xml *.mjcf);;URDF (*.urdf);;MJCF (*.xml *.mjcf);;All files (*)");
    if(path.isEmpty()) return;
    // URDF has <robot>, MJCF <mujoco>
    bool mjcf = false;
    {
        QFile f(path);
        if(f.open(QIODevice::ReadOnly)) mjcf = f.read(4096).contains("<mujoco");
    }
    const robotio::Result r = mjcf ? robotio::importMjcf(*m_scene, path) : robotio::importUrdf(*m_scene, path);
    if(!r.ok){
        QMessageBox::warning(this, "Import", QString("Could not import %1:\n\n%2").arg(QFileInfo(path).fileName(), r.error));
        return;
    }
    if(r.rootId != -1) m_scene->selectObject(r.rootId);
    m_viewport->fitAll();
    if(!r.warnings.isEmpty())
        QMessageBox::information(this, "Import", QString("Imported %1, with notes:\n\n• %2")
                                     .arg(QFileInfo(path).fileName(), r.warnings.mid(0, 12).join("\n• ")));
    showStatus(QString("Imported %1 — its joints have actuators; jog them in Actuators & Poses").arg(QFileInfo(path).fileName()));
}

void MainWindow::exportRobot(bool mjcf) {
    const QString suggested = (m_currentFile.isEmpty() ? QString("model") : QFileInfo(m_currentFile).completeBaseName())
                              + (mjcf ? ".xml" : ".urdf");
    const QString path = QFileDialog::getSaveFileName(this, mjcf ? "Export MJCF" : "Export URDF",
        QDir(QFileInfo(m_currentFile).absolutePath()).filePath(suggested), mjcf ? "MJCF (*.xml)" : "URDF (*.urdf)");
    if(path.isEmpty()) return;
    const robotio::Result r = mjcf ? robotio::exportMjcf(*m_scene, path) : robotio::exportUrdf(*m_scene, path);
    if(!r.ok){ QMessageBox::warning(this, "Export", "Export failed:\n\n" + r.error); return; }
    showStatus(QString("Exported %1 with %2 mesh file%3 in meshes/%4").arg(QFileInfo(path).fileName()).arg(r.files)
                   .arg(r.files == 1 ? "" : "s").arg(r.warnings.isEmpty() ? QString() : " — " + r.warnings.join("; ")));
}

void MainWindow::insertComponent() {
    if(m_sim->isActive()){ showStatus("Reset the simulation to insert a component", false); return; }
    TemplateDialog dlg(this, TemplateDialog::Kind::Components);
    if(dlg.exec() != QDialog::Accepted || dlg.selectedPath().isEmpty()) return;
    SceneGraph component;
    if(!ProjectSerializer::load(component, dlg.selectedPath())){
        showStatus("Could not load the component", false);
        return;
    }
    const std::vector<int> roots = mergeScene(*m_scene, component);
    // Drop it on the floor under the centre of the view
    const QVector3D at = m_viewport->camera().target();
    for(int r : roots)
        if(SceneObject* o = m_scene->getObject(r)){
            o->transform.position += QVector3D(at.x(), 0, at.z());
            emit m_scene->objectChanged(r);
        }
    if(!roots.empty()) m_scene->selectObject(roots.front());
    showStatus(QString("Inserted %1 — drag the gizmo to place it").arg(dlg.selectedName()));
}

void MainWindow::saveProject() {
    if(m_currentFile.isEmpty()){ saveProjectAs(); return; }
    if(ProjectSerializer::save(*m_scene, m_currentFile)){
        m_dirty = false;
        rememberRecentFile(m_currentFile);
        updateTitle();
        showStatus("Saved: " + QFileInfo(m_currentFile).fileName());
    } else {
        QMessageBox::critical(this, "Save Failed",
            "Could not save to:\n" + m_currentFile);
        showStatus("Save failed — check file permissions", false);
    }
}

void MainWindow::saveProjectAs() {
    QString path = QFileDialog::getSaveFileName(this, "Save Project As", "project.mstudio",
        "MotionStudio Project (*.mstudio);;JSON Files (*.json)");
    if(path.isEmpty()) return;
    m_currentFile = path;
    saveProject();
}

static constexpr int kMaxRecentFiles = 8;

void MainWindow::rememberRecentFile(const QString& path) {
    QSettings settings("MotionStudio", "MotionStudio");
    const QString absolute = QFileInfo(path).absoluteFilePath();
    QStringList recent = settings.value("file/recent").toStringList();
    recent.removeAll(absolute);
    recent.prepend(absolute);
    while(recent.size() > kMaxRecentFiles) recent.removeLast();
    settings.setValue("file/recent", recent);
}

void MainWindow::fillRecentMenu(QMenu* menu) {
    menu->clear();
    QSettings settings("MotionStudio", "MotionStudio");
    const QStringList recent = settings.value("file/recent").toStringList();
    if(recent.isEmpty()){
        menu->addAction("No recent projects")->setEnabled(false);
        return;
    }
    for(const QString& path : recent){
        const QFileInfo info(path);
        QAction* a = menu->addAction(info.fileName() + "  \u2014  " + info.absolutePath());
        a->setEnabled(info.exists());
        connect(a, &QAction::triggered, this, [this, path]{
            if(m_dirty && QMessageBox::question(this, "Open Project",
                "You have unsaved changes. Discard and open another project?",
                QMessageBox::Yes | QMessageBox::No) != QMessageBox::Yes) return;
            openFile(path);
        });
    }
    menu->addSeparator();
    menu->addAction("Clear Recent", this, []{
        QSettings("MotionStudio", "MotionStudio").remove("file/recent");
    });
}

// ── STEP import ───────────────────────────────────────────────────────────────

static bool isStepPath(const QString& path) {
    QString s = QFileInfo(path).suffix().toLower();
    return s == "step" || s == "stp";
}

void MainWindow::importStep() {
    QString path = QFileDialog::getOpenFileName(this, "Import STEP", {},
        "STEP Files (*.step *.stp *.STEP *.STP);;All Files (*)");
    if(path.isEmpty()) return;
    importStepFile(path);
}

int MainWindow::addImportedPart(const StepImporter::Part& part, int parentId) {
    return StepImporter::addToScene(*m_scene, part, parentId);
}

void MainWindow::importStepFile(const QString& path) {
    // Tried again each time, so OpenCASCADE installed meanwhile works at once
    // Without it: offer to install it, then carry on with this file
    if(!StepSupportDialog::offerInstall(m_components, this)) return;
    if(m_stepWatcher){
        showStatus("A STEP import is already in progress", false);
        return;
    }

    m_stepImportName = QFileInfo(path).fileName();

    // STEP has no up axis: ask which way the CAD model stands (most CAD is
    // Z-up, MotionStudio is Y-up). The last answer is the default.
    {
        QSettings settings("MotionStudio", "MotionStudio");
        const bool zUp = settings.value("import/step/upAxis", "Z").toString() != "Y";
        QDialog dlg(this);
        dlg.setWindowTitle("Import STEP");
        auto* lay = new QVBoxLayout(&dlg);
        auto* title = new QLabel("Which axis points up in <b>" + m_stepImportName.toHtmlEscaped() + "</b>?", &dlg);
        lay->addWidget(title);
        auto* z = new QRadioButton("Z up  (SolidWorks, NX, Creo, Inventor, CATIA, FreeCAD)", &dlg);
        auto* y = new QRadioButton("Y up  (stays as it is in the file)", &dlg);
        (zUp ? z : y)->setChecked(true);
        lay->addWidget(z);
        lay->addWidget(y);
        auto* hint = new QLabel("A Z-up model is turned upright. If it lies on its side after the import, "
                                "undo and import again with the other axis.", &dlg);
        hint->setObjectName("hint");
        hint->setWordWrap(true);
        lay->addWidget(hint);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
        buttons->button(QDialogButtonBox::Ok)->setText("Import");
        connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        lay->addWidget(buttons);
        if(dlg.exec() != QDialog::Accepted) return;
        m_stepUpAxis = z->isChecked() ? StepImporter::UpAxis::Z : StepImporter::UpAxis::Y;
        settings.setValue("import/step/upAxis", z->isChecked() ? "Z" : "Y");
    }

    // Large assemblies take a while to translate and mesh: run it off the GUI
    // thread so the window keeps painting, with a modal dialog showing the
    // stage, percentage and time left (and a Cancel)
    m_stepProgress = new ImportProgressDialog(path, this);
    m_stepProgress->show();

    m_stepWatcher = new QFutureWatcher<StepImportResult>(this);
    connect(m_stepWatcher, &QFutureWatcher<StepImportResult>::finished,
            this, &MainWindow::onStepImportFinished);

    QFuture<StepImportResult> future = QtConcurrent::run(
        [path, progress = m_stepProgress->callback()]() -> StepImportResult {
            StepImportResult r;
            r.ok = StepImporter::importFile(path, r.root, r.error, progress);
            return r;
        });
    m_stepWatcher->setFuture(future);
}

void MainWindow::onStepImportFinished() {
    StepImportResult result = m_stepWatcher->result();

    const bool cancelled = m_stepProgress->cancelRequested();
    const double seconds = m_stepProgress->elapsedSeconds();
    m_stepProgress->finish(result.ok && !cancelled);
    m_stepProgress->hide();
    m_stepProgress->deleteLater();
    m_stepProgress = nullptr;
    m_stepWatcher->deleteLater();
    m_stepWatcher = nullptr;

    // Cancelled while reading (which can't stop): the import finished anyway
    if(cancelled){
        showStatus("STEP import cancelled");
        return;
    }
    if(!result.ok){
        QMessageBox::critical(this, "STEP Import Failed",
            "Could not import:\n" + m_stepImportName + "\n\n" + result.error);
        showStatus("STEP import failed", false);
        return;
    }

    StepImporter::applyUpAxis(result.root, m_stepUpAxis);
    int rootId = addImportedPart(result.root, -1);
    m_scene->selectObject(rootId);

    // Count leaf parts for the status message
    int partCount = 0;
    std::function<void(const StepImporter::Part&)> count = [&](const StepImporter::Part& p){
        if(p.mesh) partCount++;
        for(const auto& c : p.children) count(c);
    };
    count(result.root);
    showStatus(QString("Imported %1  —  %2 part%3 in %4 s")
        .arg(m_stepImportName).arg(partCount).arg(partCount == 1 ? "" : "s")
        .arg(seconds < 10 ? QString::number(seconds, 'f', 1) : QString::number(qRound(seconds))));
}

// ── Drag & drop ───────────────────────────────────────────────────────────────

void MainWindow::dragEnterEvent(QDragEnterEvent* e) {
    if(!e->mimeData()->hasUrls()) return;
    for(const QUrl& url : e->mimeData()->urls()){
        if(url.isLocalFile() && isStepPath(url.toLocalFile())){
            e->acceptProposedAction();
            return;
        }
    }
}

void MainWindow::dropEvent(QDropEvent* e) {
    for(const QUrl& url : e->mimeData()->urls()){
        if(url.isLocalFile() && isStepPath(url.toLocalFile()))
            importStepFile(url.toLocalFile());
    }
    e->acceptProposedAction();
}

// ── Object actions ────────────────────────────────────────────────────────────

void MainWindow::addObject(PrimitiveType type) {
    static const char* names[] = {"Cube","Cylinder","Sphere","Capsule","Basket"};
    int parentId = m_scene->selectedObjectId();
    int id = m_scene->addObject(names[int(type)], type, parentId == -1 ? -1 : parentId);
    if(parentId == -1){
        if(auto* obj = m_scene->getObject(id))
            obj->transform.position = {0, 0.5f, 0};
    }
    m_scene->selectObject(id);
    showStatus(QString("Added %1").arg(names[int(type)]));
}

void MainWindow::addJointToSelected() {
    int id = m_scene->selectedObjectId();
    if(id == -1){
        showStatus("Select a child object first, then click Add Joint", false);
        return;
    }
    SceneObject* obj = m_scene->getObject(id);
    if(!obj || obj->parentId == -1){
        showStatus("Object must have a parent to add a joint — select a child object", false);
        return;
    }
    if(m_scene->jointForChild(id)){
        showStatus("This object already has a joint — edit it in the Properties panel", false);
        return;
    }
    Joint j;
    j.name         = obj->name + "_joint";
    j.parentBodyId = obj->parentId;
    j.childBodyId  = id;
    m_scene->addJoint(j);
    showStatus("Joint added to " + obj->name + "  — configure it in Properties");
}

void MainWindow::addMotorToSelected() {
    int id = m_scene->selectedObjectId();
    if(id == -1){ showStatus("Select an object first", false); return; }
    Joint* joint = m_scene->jointForChild(id);
    if(!joint){ showStatus("Add a joint to this object first", false); return; }
    if(m_scene->motorForJoint(joint->id)){ showStatus("This joint already has an actuator", false); return; }
    int mid = m_scene->addActuatorForJoint(joint->id);
    const Motor* m = m_scene->getMotor(mid);
    showStatus(QString("Actuator %1 added — drive it from a sequence in the Automation panel").arg(m ? m->name : ""));
}

void MainWindow::duplicateObject(int id) {
    const SceneObject* obj = m_scene->getObject(id);
    if(!obj){ showStatus("Nothing selected", false); return; }
    if(m_sim->isActive()){ showStatus("Reset the simulation before duplicating", false); return; }
    const QString name = obj->name;
    const int copyId = m_scene->duplicateObject(id);
    m_scene->selectObject(copyId);
    showStatus("Duplicated " + name + " — drag the gizmo to move the copy");
}

void MainWindow::deleteSelected() {
    int id = m_scene->selectedObjectId();
    if(id == -1){ showStatus("Nothing selected", false); return; }
    QString name = m_scene->getObject(id) ? m_scene->getObject(id)->name : "object";
    m_scene->removeObject(id);
    showStatus("Deleted " + name);
}

// Ctrl+G: puts the selection into a new empty frame at its centre, under the
// objects' common parent; nothing moves in the world
void MainWindow::groupObjects(std::vector<int> ids) {
    if(ids.empty() && m_scene->selectedObjectId() != -1) ids.push_back(m_scene->selectedObjectId());
    if(ids.empty()){ showStatus("Select the objects to group first", false); return; }
    if(m_sim->isActive()){ showStatus("Reset the simulation to group objects", false); return; }
    bool ok = false;
    const QString name = QInputDialog::getText(this, "Group", "Group name:", QLineEdit::Normal, "Group", &ok).trimmed();
    if(!ok || name.isEmpty()) return;
    const int group = m_scene->groupObjects(ids, name);
    if(group == -1){ showStatus("Nothing to group", false); return; }
    m_scene->selectObject(group);
    const int n = int(m_scene->getObject(group)->childIds.size());
    showStatus(QString("Grouped %1 object%2 into \"%3\"").arg(n).arg(n == 1 ? "" : "s").arg(name));
}

// Hierarchy drag & drop (and Move to Top Level): the objects keep their place
// in the world and their joints, except at the top level, where a part has no
// parent for its joint to move it on
void MainWindow::moveObjects(const std::vector<int>& ids, int parentId) {
    if(m_sim->isActive()){ showStatus("Reset the simulation to move objects in the hierarchy", false); return; }
    auto given = [&](int id){ return std::find(ids.begin(), ids.end(), id) != ids.end(); };
    int moved = 0;
    QStringList dropped, cycles;
    for(int id : ids){
        const SceneObject* o = m_scene->getObject(id);
        if(!o || o->parentId == parentId) continue;
        bool under = false;   // comes along with a moved ancestor
        for(const SceneObject* p = m_scene->getObject(o->parentId); p && !under; p = m_scene->getObject(p->parentId))
            under = given(p->id);
        if(under) continue;
        const Joint* j = m_scene->jointForChild(id);
        const int jointId = j ? j->id : -1;
        const QString jointName = j ? (j->name.isEmpty() ? o->name : j->name) : QString();
        if(m_scene->setParent(id, parentId) == SceneGraph::ReparentResult::WouldCreateCycle){
            cycles << o->name;
            continue;
        }
        ++moved;
        if(jointId != -1 && !m_scene->getJoint(jointId)) dropped << jointName;
    }
    if(!cycles.isEmpty()){
        showStatus(QString("Can't put \"%1\" inside itself").arg(cycles.join("\", \"")), false);
        return;
    }
    if(!moved) return;
    const SceneObject* p = m_scene->getObject(parentId);
    QString msg = QString("Moved %1 object%2 %3").arg(moved).arg(moved == 1 ? "" : "s")
                      .arg(p ? "into \"" + p->name + "\"" : QString("to the top level"));
    if(!dropped.isEmpty())
        msg += QString("  —  removed joint%1 \"%2\": a top-level part has no parent to move on")
                   .arg(dropped.size() == 1 ? "" : "s", dropped.join("\", \""));
    showStatus(msg, dropped.isEmpty());
}

// Alt+V: hides the selection (every item picked in the Hierarchy), or shows
// it again when it is all hidden. Hidden parts still simulate and are sensed.
void MainWindow::toggleHiddenSelected() {
    std::vector<int> ids = m_hierarchy ? m_hierarchy->selectedIds() : std::vector<int>{};
    if(ids.empty() && m_scene->selectedObjectId() != -1) ids.push_back(m_scene->selectedObjectId());
    if(ids.empty()){ showStatus("Nothing selected to hide or show", false); return; }
    const bool hidden = m_scene->toggleHidden(ids);
    const SceneObject* first = m_scene->getObject(ids.front());
    const QString what = ids.size() == 1 ? (first ? "\"" + first->name + "\"" : QString("object"))
                                         : QString("%1 objects").arg(ids.size());
    if(hidden){ showStatus("Hid " + what + "  —  Alt+V shows it again"); return; }
    // Shown, unless a hidden parent still hides it
    for(int id : ids)
        if(int by = m_scene->hiddenBy(id); by != -1){
            showStatus(QString("Showing %1, but it is inside hidden \"%2\"  —  select that and press Alt+V")
                           .arg(what, m_scene->getObject(by)->name), false);
            return;
        }
    showStatus("Showing " + what);
}

void MainWindow::showAllHidden() {
    int n = 0;
    std::vector<int> ids;
    for(const auto& [id, obj] : m_scene->allObjects()) if(obj.hidden) ids.push_back(id);
    for(int id : ids){ m_scene->setHidden(id, false); ++n; }
    showStatus(n ? QString("Showing %1 hidden object%2").arg(n).arg(n == 1 ? "" : "s")
                 : QString("Nothing is hidden"), n > 0);
}

// ── Sim slots ─────────────────────────────────────────────────────────────────

void MainWindow::onSimStateChanged(bool running) {
    showStatus(running ? "Simulation running  —  Space to pause" : "Simulation paused");
}

void MainWindow::onSimActiveChanged(bool active) {
    m_viewport->setIkAvailable(!active);
    m_viewport->setAssemblyAvailable(!active);
    m_assembleAction->setEnabled(!active);
    m_properties->setSimulationActive(active);
    updateUndoActions();
    if (!active) {
        m_viewport->setSimulationOverlay({}, {});
        m_viewport->setFootprints({});
        showStatus("Reset — scene restored, definitions editable");
    }
}

void MainWindow::onSimStartFailed(const QStringList& errors) {
    m_automationDock->show();
    m_automationDock->raise();
    QString list = errors.mid(0, 12).join("\n• ");
    if (errors.size() > 12) list += QString("\n… and %1 more").arg(errors.size() - 12);
    QMessageBox::warning(this, "Cannot Start Simulation",
        "The automation definitions have problems:\n\n• " + list +
        "\n\nFix them in the Automation panel (fields with errors are outlined in red).");
    showStatus(QString("Cannot start — %1 problem%2 in the automation logic")
                   .arg(errors.size()).arg(errors.size() == 1 ? "" : "s"), false);
}

void MainWindow::updateSimulationOverlay() {
    AutomationEngine* ae = m_sim->automation();
    if (!ae->isActive()) { m_viewport->setSimulationOverlay({}, {}); m_viewport->setFootprints({}); return; }
    if (m_sim->isScrubbing()) {
        m_viewport->setFootprints({});
        m_viewport->setSimulationOverlay({}, {QString("Recorded run at t = %1 s — Play or Live to continue")
                                                  .arg(m_sim->recording().time(m_sim->viewFrame()), 0, 'f', 2)});
        return;
    }

    // Tint each moving actuator's driven link plus everything rigidly attached
    // to it (descendants reached without crossing another joint).
    QSet<int> moving;
    std::function<void(int)> addRigid = [&](int oid) {
        moving.insert(oid);
        if (const SceneObject* o = m_scene->getObject(oid))
            for (int c : o->childIds)
                if (!m_scene->jointForChild(c)) addRigid(c);
    };
    for (int mid : ae->movingMotors()) {
        const Motor* m = m_scene->getMotor(mid);
        const Joint* j = m ? m_scene->getJoint(m->jointId) : nullptr;
        if (j) addRigid(j->childBodyId);
    }
    QStringList lines = ae->activeOperationLabels();
    // Walks: their footprints on the floor, and a line for each a program commanded
    std::vector<Viewport::Footprint> prints;
    for (const AutomationEngine::WalkView& w : ae->walks()) {
        for (const gait::Walker::Print& p : w.prints)
            prints.push_back({p.frame, float(w.footLength), float(w.footWidth), p.side, p.done});
        const SceneObject* robot = m_scene->getObject(w.root);
        if (w.motion && robot)
            lines << QString("%1 walking: step %2 of %3").arg(robot->name).arg(std::min(w.stepsDone + 1, w.steps)).arg(w.steps);
    }
    m_viewport->setFootprints(std::move(prints));
    QStringList flow;
    for (auto& [id, src] : m_scene->allSources())
        flow << QString("%1 %2 made").arg(src.name).arg(ae->sourceCount(id));
    for (auto& [id, sink] : m_scene->allSinks())
        flow << QString("%1 %2 taken").arg(sink.name).arg(ae->sinkCount(id));
    if (!flow.isEmpty()) lines << flow.join("  ·  ");
    QSet<int> interfering;
    for (int id : m_sim->interference().interfering()) interfering.insert(id);
    for (const auto& e : m_sim->interference().events()) {
        if (!e.ongoing) continue;
        const SceneObject* a = m_scene->getObject(e.a);
        const SceneObject* b = m_scene->getObject(e.b);
        lines << QString("⚠ %1 passes through %2").arg(a ? a->name : "?", b ? b->name : "?");
    }
    m_viewport->setSimulationOverlay(moving, lines, interfering);
}

void MainWindow::updateUndoActions() {
    // Undo/redo rebuild the scene from a snapshot, which would pull the rug
    // out from under a running simulation — only allow them while stopped.
    bool idle = !m_sim->isActive();
    m_undoAction->setEnabled(idle && m_undo->canUndo());
    m_redoAction->setEnabled(idle && m_undo->canRedo());
}

void MainWindow::onTimeUpdated(double seconds) {
    m_timeLabel->setText(QString("t = %1 s").arg(seconds, 0, 'f', 3));
}
