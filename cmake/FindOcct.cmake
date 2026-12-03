# Finds OpenCASCADE (OCCT) for STEP import. Sets:
#   OCCT_FOUND         TRUE when found
#   OCCT_VERSION       e.g. 7.9.3 (from Standard_Version.hxx)
#   OCCT_INCLUDE       the folder holding Standard.hxx
#   OCCT_LIBRARY_DIR   the folder holding the TK* libraries
#   OCCT_BIN_DIRS      Windows: folders holding the OCCT and third-party DLLs
#   OCCT_STEP_TOOLKITS the toolkits STEP import links, lowest first
# and the interface target occt::step (includes as SYSTEM, links the toolkits).
#
# Looked for in this order:
#   1. Windows: $ENV{MS_OCCT_DIR}, else D:/occt/7.9.3, in either layout:
#        - from get-occt.ps1 (README): inc/, lib/, bin/
#        - an extracted official release zip (opencascade-7.9.3-vc14-64):
#          inc/, win64/vc14/lib, win64/vc14/bin, ../3rdparty-vc14-64/*/bin[/win64]
#   2. find_package(OpenCASCADE CONFIG) (vcpkg, self-built installs)
#   3. find_path / find_library (Debian/Ubuntu libocct-*-dev packages)
# On Linux 3 comes before 2, so the distribution's OCCT is found exactly as
# before this file existed.

set(OCCT_FOUND FALSE)
unset(OCCT_INCLUDE)
unset(OCCT_LIBRARY_DIR)
set(OCCT_BIN_DIRS "")

# 1. Windows folder layouts
if(WIN32)
    if(DEFINED ENV{MS_OCCT_DIR} AND NOT "$ENV{MS_OCCT_DIR}" STREQUAL "")
        file(TO_CMAKE_PATH "$ENV{MS_OCCT_DIR}" _occt_dir)
    else()
        set(_occt_dir "D:/occt/7.9.3")
    endif()
    if(EXISTS "${_occt_dir}/inc/Standard.hxx" AND EXISTS "${_occt_dir}/lib/TKernel.lib")
        set(OCCT_INCLUDE "${_occt_dir}/inc")
        set(OCCT_LIBRARY_DIR "${_occt_dir}/lib")
        set(OCCT_BIN_DIRS "${_occt_dir}/bin")
    elseif(EXISTS "${_occt_dir}/inc/Standard.hxx" AND EXISTS "${_occt_dir}/win64/vc14/lib/TKernel.lib")
        set(OCCT_INCLUDE "${_occt_dir}/inc")
        set(OCCT_LIBRARY_DIR "${_occt_dir}/win64/vc14/lib")
        set(OCCT_BIN_DIRS "${_occt_dir}/win64/vc14/bin")
        # OpenVR keeps its DLL one level deeper (bin/win64)
        file(GLOB _occt_3rd LIST_DIRECTORIES true
             "${_occt_dir}/../3rdparty-vc14-64/*/bin" "${_occt_dir}/../3rdparty-vc14-64/*/bin/win64")
        foreach(_d IN LISTS _occt_3rd)
            get_filename_component(_d "${_d}" ABSOLUTE)
            list(APPEND OCCT_BIN_DIRS "${_d}")
        endforeach()
    endif()
endif()

# 2. A CMake package
macro(_occt_from_package)
    if(NOT OCCT_INCLUDE)
        find_package(OpenCASCADE CONFIG QUIET)
        if(OpenCASCADE_FOUND AND EXISTS "${OpenCASCADE_INCLUDE_DIR}/Standard.hxx")
            set(OCCT_INCLUDE "${OpenCASCADE_INCLUDE_DIR}")
            set(OCCT_LIBRARY_DIR "${OpenCASCADE_LIBRARY_DIR}")
            if(WIN32 AND OpenCASCADE_BINARY_DIR)
                set(OCCT_BIN_DIRS "${OpenCASCADE_BINARY_DIR}")
            endif()
        endif()
    endif()
endmacro()

# 3. System packages (headers in <prefix>/include/opencascade)
macro(_occt_from_system)
    if(NOT OCCT_INCLUDE)
        find_path(OCCT_INCLUDE_DIR NAMES opencascade/STEPCAFControl_Reader.hxx)
        find_library(OCCT_TKERNEL_LIB NAMES TKernel)
        if(OCCT_INCLUDE_DIR AND OCCT_TKERNEL_LIB)
            set(OCCT_INCLUDE "${OCCT_INCLUDE_DIR}/opencascade")
            get_filename_component(OCCT_LIBRARY_DIR "${OCCT_TKERNEL_LIB}" DIRECTORY)
        endif()
    endif()
endmacro()

if(WIN32)
    _occt_from_package()
    _occt_from_system()
else()
    _occt_from_system()
    _occt_from_package()
endif()

if(OCCT_INCLUDE AND EXISTS "${OCCT_INCLUDE}/STEPCAFControl_Reader.hxx")
    file(STRINGS "${OCCT_INCLUDE}/Standard_Version.hxx" _occt_ver
         REGEX "^#define OCC_VERSION_COMPLETE \"[^\"]+\"")
    string(REGEX REPLACE ".*\"([^\"]+)\".*" "\\1" OCCT_VERSION "${_occt_ver}")

    # OCCT 7.8 merged the STEP toolkits (TKSTEP*, TKXDESTEP) into TKDE + TKDESTEP;
    # its XCAF reader also needs TKVCAF, TKService and TKV3d at link time.
    set(OCCT_STEP_TOOLKITS
        TKernel TKMath TKG2d TKG3d TKGeomBase TKBRep
        TKGeomAlgo TKTopAlgo TKShHealing TKMesh TKXSBase)
    # Plain file checks, not find_library: its cache would outlive a change of MS_OCCT_DIR
    file(GLOB _occt_destep "${OCCT_LIBRARY_DIR}/TKDESTEP.lib" "${OCCT_LIBRARY_DIR}/libTKDESTEP.so*")
    file(GLOB _occt_xdestep "${OCCT_LIBRARY_DIR}/TKXDESTEP.lib" "${OCCT_LIBRARY_DIR}/libTKXDESTEP.so*")
    set(_occt_step_lib FALSE)
    if(_occt_destep)
        list(APPEND OCCT_STEP_TOOLKITS TKDE TKDESTEP TKCDF TKLCAF TKCAF TKVCAF TKXCAF TKService TKV3d)
        set(_occt_step_lib TRUE)
    elseif(_occt_xdestep)
        list(APPEND OCCT_STEP_TOOLKITS TKSTEPBase TKSTEPAttr TKSTEP209 TKSTEP TKCDF TKLCAF TKCAF TKXCAF TKXDESTEP)
        set(_occt_step_lib TRUE)
    endif()
endif()

if(OCCT_INCLUDE AND _occt_step_lib)
    if(NOT TARGET occt::step)
        add_library(occt::step INTERFACE IMPORTED)
        target_include_directories(occt::step INTERFACE "${OCCT_INCLUDE}")
        target_link_directories(occt::step INTERFACE "${OCCT_LIBRARY_DIR}")
        target_link_libraries(occt::step INTERFACE ${OCCT_STEP_TOOLKITS})
    endif()
    set(OCCT_FOUND TRUE)
endif()
