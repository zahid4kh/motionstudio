/* Force-included into open62541's ua_util.c on Windows. With
 * UA_MULTITHREADING 0, open62541 v1.4.16 never includes <windows.h> there,
 * so SecureZeroMemory (an inline in the Windows SDK) is undeclared and the
 * link fails. Lean, so winsock.h doesn't clash with winsock2.h. */
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
