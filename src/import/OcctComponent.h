#pragma once
#include "io/ComponentManager.h"
#include "StepBackend.h"

// OpenCASCADE as an in-app component (Tools › STEP Import Support): from the
// MotionStudio runtime pack when it is published, else from the official
// release zip, taking only the DLLs STEP import needs (cmake/occt-runtime.txt)
// and the licence texts. Installed in <components>/occt/<version>, the third
// place StepBackend looks. Windows only (MS_COMPONENTS).
namespace occtcomponent {

inline const char* kId = "occt";

ComponentManager::Component make();
// The official zip's entry → path in the component folder, or empty to skip
QString mapOfficialEntry(const QString& entry);
// "Use an existing installation…": checks a folder holding OCCT's DLLs (a
// pack, an extracted release or a bin folder) without loading anything, and
// stores it as QSettings occt/dir when it would work. Otherwise the status
// says why not (another version, a DLL missing) and nothing is stored.
StepBackend::Status useExisting(const QString& dir);

} // namespace occtcomponent
