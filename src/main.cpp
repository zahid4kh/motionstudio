#include "core/Catalog.h"
#include <QApplication>
#include <QFileInfo>
#include <QTimer>
#include <QIcon>
#include <QSurfaceFormat>
#include "MainWindow.h"
#include "ui/Theme.h"

#ifdef Q_OS_WIN
#include <windows.h>
#include <shobjidl.h>

// Hybrid-GPU laptops: ask the NVIDIA and AMD drivers for the discrete GPU,
// or the viewport runs on the integrated one.
extern "C" {
__declspec(dllexport) unsigned long NvOptimusEnablement = 1;
__declspec(dllexport) int AmdPowerXpressRequestHighPerformance = 1;
}
#endif

int main(int argc, char* argv[]) {
#ifdef Q_OS_WIN
    // One identity for the taskbar, pinned shortcuts and the installer's Start menu entry
    SetCurrentProcessExplicitAppUserModelID(L"MotionStudio.MotionStudio");
#endif
    QSurfaceFormat fmt;
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    fmt.setSamples(4); // MSAA
#ifdef Q_OS_WIN
    // Not forward-compatible: such a context refuses every glLineWidth above 1
    // (Intel's driver does), so joint arrows, the gizmo and footprints would
    // all be hairlines
    fmt.setOption(QSurfaceFormat::DeprecatedFunctions);
#endif
    QSurfaceFormat::setDefaultFormat(fmt);

    QApplication app(argc, argv);
    catalog::initResources();   // templates, library, help (core.qrc)
    app.setApplicationName("MotionStudio");
    app.setApplicationVersion(MS_VERSION);
    app.setDesktopFileName("motionstd");
    app.setWindowIcon(QIcon(":/icon.png"));
    Theme::apply(app);

    MainWindow window;
    window.show();

    // Optional: project file to open (or STEP file to import) on startup
    const QStringList args = app.arguments();
    if (args.size() > 1 && !args.at(1).startsWith('-')) {
        const QString suffix = QFileInfo(args.at(1)).suffix().toLower();
        if (suffix == "step" || suffix == "stp")
            QTimer::singleShot(0, &window, [&window, path = args.at(1)] { window.importStepFile(path); });
        else
            window.openFile(args.at(1));
    }

    return app.exec();
}
