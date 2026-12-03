// The MotionStudioStep plugin's one export (see StepOcct.h)
#include "StepOcct.h"

#ifdef _WIN32
#define MS_STEP_EXPORT extern "C" __declspec(dllexport)
#else
#define MS_STEP_EXPORT extern "C" __attribute__((visibility("default")))
#endif

MS_STEP_EXPORT const MsStepPlugin* msStepPlugin() {
    static const MsStepPlugin plugin{kMsStepPluginAbi, StepOcct::occtVersion(), &StepOcct::importFile};
    return &plugin;
}
