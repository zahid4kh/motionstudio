# Where the app downloads OpenCASCADE for STEP import (Tools › STEP Import
# Support), pinned by URL, SHA-256 and size. Generates OcctRuntime.h.
#
# A. MotionStudio runtime pack (preferred, ~23 MB): the DLLs on
#    occt-runtime.txt, their licences and a manifest, built by
#    scripts\win\occt\make-occt-runtime.ps1 and attached to a GitHub release
#    of the MotionStudio repo. Empty until it is published; then the app uses
#    source B.
# B. The official OCCT release zip (~250 MB): the app takes only the DLLs on
#    occt-runtime.txt and the licence texts out of it, then deletes it.
# QSettings occt/downloadUrl overrides the URL (mirrors); the hash always applies.

set(MS_OCCT_RUNTIME_VERSION "7.9.3")

set(MS_OCCT_PACK_URL "")
set(MS_OCCT_PACK_SHA256 "")
set(MS_OCCT_PACK_SIZE 0)

set(MS_OCCT_ZIP_URL "https://github.com/Open-Cascade-SAS/OCCT/releases/download/V7_9_3/opencascade-7.9.3-vc14-64-combined.zip")
set(MS_OCCT_ZIP_SHA256 "afbef3457fbc4a2bdca0608e0fe284392f51e4c2c42ccbfb9df7168d8e4eb9b3")
set(MS_OCCT_ZIP_SIZE 258814881)

# The runtime DLL list, as a C array
file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/occt-runtime.txt" _occt_runtime_lines)
set(MS_OCCT_RUNTIME_DLLS "")
foreach(_line IN LISTS _occt_runtime_lines)
    string(STRIP "${_line}" _line)
    if(_line STREQUAL "" OR _line MATCHES "^#")
        continue()
    endif()
    string(APPEND MS_OCCT_RUNTIME_DLLS "    \"${_line}\",\n")
endforeach()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/occt-runtime.txt")

configure_file("${CMAKE_CURRENT_LIST_DIR}/OcctRuntime.h.in" "${CMAKE_BINARY_DIR}/generated/OcctRuntime.h" @ONLY)
