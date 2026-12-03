#pragma once
#include "StepImporter.h"
#include <QString>
#include <QStringList>

// Where STEP import comes from. Linux builds compile OpenCASCADE in
// (BuiltIn). Windows builds load the MotionStudioStep plugin at run time,
// with OCCT's DLLs from the first of these folders that holds them:
//   1. QSettings occt/dir (the user's own installation),
//   2. <exe dir>/occt/bin (bundled by the full installer),
//   3. <componentsRoot()>/occt/<version>/bin (installed from
//      inside the app),
//   4. dev builds: the OCCT that CMake found (skipped when MS_NO_DEV_OCCT=1).
// So the app starts without OCCT, and an OCCT installed later works at once.
namespace StepBackend {

enum class State {
    BuiltIn,        // compiled into the app
    Ready,          // plugin loaded
    NotInstalled,   // no OCCT found
    Broken,         // OCCT or the plugin found but unusable (message says why)
    NoPlugin,       // built without STEP import
};

struct Status {
    State   state = State::NoPlugin;
    QString occtVersion;   // of the OCCT in use, or the one expected
    QString occtDir;       // the folder its DLLs come from (Ready, Broken)
    QString message;       // for people: what is wrong and what to do
};

// The current state; loads first if nothing was tried yet
Status status();
// Tries to load the plugin (again, after a failure: call it after installing
// OCCT). Never crashes on a bad installation: that becomes Broken.
Status load();
bool available();
// Where components installed from inside the app live, shared by the app
// and motionstudio-server: %LOCALAPPDATA%\MotionStudio\components
QString componentsRoot();
// Look only in `dir` (motionstudio-server --occt), before anything loads;
// ignored where STEP import is built in
void setFirstDir(const QString& dir);
bool importFile(const QString& path, StepImporter::Part& rootOut, QString& errorOut,
                const StepImporter::ProgressFn& progress);

// The OCCT version this build needs (the plugin's), e.g. "7.9.3"; empty
// without STEP import
QString requiredOcctVersion();
// Folders holding OCCT's DLLs for an installation at `root`: a runtime pack
// or get-occt folder (bin), an extracted official release
// (opencascade-*/win64/vc14/bin plus 3rdparty-*/…/bin), or a bin folder
// itself. Empty when `root` holds no OCCT.
QStringList binDirsFor(const QString& root);
// What load() would find for the folders `dirs` (tests, "Use an existing
// installation…"): NotInstalled, Broken or Ready, without loading anything
// when the folders hold no OCCT
Status check(const QStringList& dirs);

} // namespace StepBackend
