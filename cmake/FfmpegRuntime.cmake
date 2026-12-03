# Where the app downloads ffmpeg for video export (Export Video › Download
# ffmpeg, Windows), pinned by URL, SHA-256 and size. Generates FfmpegRuntime.h.
#
# An LGPL build from the FFmpeg-Builds project (github.com/BtbN/FFmpeg-Builds):
# the "shared" zip (ffmpeg.exe plus its DLLs, about 78 MB). The app takes only
# bin/ffmpeg.exe, the DLLs and LICENSE.txt out of it, then deletes it. Pin a
# month-end autobuild: the project keeps those for about two years, the daily
# ones only for days. QSettings ffmpeg/downloadUrl overrides the URL (mirrors);
# the hash always applies.

set(MS_FFMPEG_VERSION "8.1.3")
set(MS_FFMPEG_ZIP_URL "https://github.com/BtbN/FFmpeg-Builds/releases/download/autobuild-2026-11-30-12-45/ffmpeg-n8.1.3-1018-g945159fc5b-win64-lgpl-shared-8.1.zip")
set(MS_FFMPEG_ZIP_SHA256 "ee25bbe9f737686b2184ff119cada3f3db3371e73d9a5839c63feaee84537d4e")
set(MS_FFMPEG_ZIP_SIZE 81589449)
# The DLLs ffmpeg.exe of that build loads
set(MS_FFMPEG_DLLS avcodec-62.dll avformat-62.dll avutil-60.dll avfilter-11.dll avdevice-62.dll swresample-6.dll swscale-9.dll)

set(MS_FFMPEG_DLL_LIST "")
foreach(_dll IN LISTS MS_FFMPEG_DLLS)
    string(APPEND MS_FFMPEG_DLL_LIST "    \"${_dll}\",\n")
endforeach()
configure_file("${CMAKE_CURRENT_LIST_DIR}/FfmpegRuntime.h.in" "${CMAKE_BINARY_DIR}/generated/FfmpegRuntime.h" @ONLY)
