#pragma once
#include "import/StepImporter.h"

// STEP import with OpenCASCADE (StepOcct.cpp). Linked into MotionStudioCore
// when OCCT is compiled in; otherwise built as the MotionStudioStep plugin,
// which StepBackend loads at run time.
namespace StepOcct {

bool importFile(const QString& path, StepImporter::Part& rootOut, QString& errorOut,
                const StepImporter::ProgressFn& progress);
// OCC_VERSION_COMPLETE of the headers it was built with, e.g. "7.9.3"
const char* occtVersion();

} // namespace StepOcct

// What the plugin exports, as `const MsStepPlugin* msStepPlugin()`. Qt and STL
// types cross the boundary: the plugin and the app are always built together,
// with the same compiler and Qt.
struct MsStepPlugin {
    int abi;                    // kMsStepPluginAbi when it was built
    const char* occtVersion;    // OCC_VERSION_COMPLETE
    bool (*importFile)(const QString&, StepImporter::Part&, QString&, const StepImporter::ProgressFn&);
};
// Bump when MsStepPlugin, StepImporter::Part, Progress or MeshGeometry change
constexpr int kMsStepPluginAbi = 1;
using MsStepPluginEntry = const MsStepPlugin* (*)();
