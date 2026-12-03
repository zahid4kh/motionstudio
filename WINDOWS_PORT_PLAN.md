# MotionStudio on Windows: port plan

This plan is for Claude Code running on the owner's Windows laptop, on the
`windows-port` branch. It was written on the Linux machine after reading the
code. Work through it phase by phase, ticking the boxes (`- [x]`) in this file
as you go. Line numbers are from commit `0a028f6`; search by name if they have
moved.

---

## 0. Ground rules (read first)

- **Commits:** commit each feature on its own as soon as it builds and its
  tests pass. Never put a whole session in one commit. Messages are short plain
  sentences, like the history ("Draw a walking robot's footprints in the
  viewport"). Tick this plan's boxes in the same commit as the work.
- **Never push** and never merge into `main`. The owner pushes and merges.
- **Linux must keep working.** Every change must still build and pass the tests
  on Linux (GCC, Qt 6.4.2, OCCT 7.6.3, MuJoCo 3.10.0). Put Windows-only code
  under `#ifdef Q_OS_WIN` / `if(WIN32)`.
- **Two Qt versions.** Windows has **Qt 6.11.3**, Linux has **Qt 6.4.2**. Code
  that compiles on Windows can still fail on Linux. Any API added after 6.4
  must sit behind `#if QT_VERSION >= QT_VERSION_CHECK(6, x, 0)` with a 6.4
  fallback. Fix deprecation warnings from 6.11 in a way that still compiles on
  6.4; don't just silence them.
- **Everything happens inside the app.** The owner must never need an external
  tool to use a feature. No "install X from the web and put it on PATH" for end
  users. Build-time developer tools are fine.
- **Secrets:** never read, print or edit `~/.pypirc`, `~/.gradle/gradle.properties`
  (the signing key) or any token. Don't commit secrets.
- **Ask before installing software** on the laptop. Give the owner
  step-by-step instructions when they have to click through something.
- Nothing hardware-specific (no ESP32, no particular PLC).
- **Scripts live in `scripts/`, which is gitignored.** Every build, run, test,
  packaging and OCCT helper script you write goes there, in the folder for its
  purpose. Never put them in the repo root, `windows/` or `api/`:
  ```
  scripts/                 (gitignored: add `scripts/` to .gitignore)
    win/build/             configure + build (build.ps1, run.ps1, run.bat)
    win/test/              core tests, API library live tests (test.ps1, api-tests.ps1, …)
    win/occt/              get-occt.ps1/.bat, make-occt-runtime.ps1
    win/package/           package.ps1 (installer + portable zip), check-package.ps1
    linux/…                only if a Linux counterpart is needed later
  ```
  Consequences:
  - The scripts are **not in the repo**, so nothing committed may depend on
    them. CMake, the app, the tests and the docs must work without them.
  - The README must explain each step in plain commands (what the script
    would do), not "run scripts\win\…".
  - Existing committed scripts (`run.sh`, `api/cpp/tests/run.sh`,
    `api/python/package.sh`, `api/cpp/package.sh`) stay where they are; don't
    move them without asking.
  - Committed **data** the scripts read stays in the repo:
    `cmake/occt-runtime.txt`, `windows/licenses/`, `windows/MotionStudio.iss`,
    `resources/windows/`.
- `CLAUDE.md` is **gitignored**, so it is not in the clone. If the owner copies
  it over, read it: it documents the architecture in detail. Otherwise §1 is the
  short version.
- **GUI testing.** You probably can't drive the GUI yourself on Windows. Where a
  phase needs eyes on the app, write a short numbered click list for the owner
  and wait for the result.

---

## 1. Context

MotionStudio is a Qt 6 / OpenGL 3.3 digital-twin and robot simulation app
(C++20, CMake). The pieces:

| Piece | Where | Notes |
|---|---|---|
| `MotionStudioCore` (static lib) | `src/scene`, `src/automation`, `src/physics`, `src/io`, `src/import`, `src/robot`, `src/serialization` | No widgets or OpenGL; linked by the app, the server and the tests |
| `MotionStudio` (GUI app) | `src/main.cpp`, `src/MainWindow.cpp`, `src/ui`, `src/viewport` | Theme in `src/ui/Theme.cpp` (one app-wide stylesheet; never `setStyleSheet` in widgets) |
| `motionstudio-server` (console) | `src/server/main.cpp` | Headless robot API (+ `--opcua`) |
| `MotionStudioTests` | `tests/main.cpp` | `-DMOTIONSTUDIO_TESTS=ON`; exit code 0 = pass; ~93 tests |
| API libraries | `api/python`, `api/cpp`, `api/kotlin` | JSON lines over TCP, port 5800; live tests start `motionstudio-server` |

Dependencies:

| Dependency | How it is found today | Required? |
|---|---|---|
| Qt 6 (Core Gui Widgets OpenGL OpenGLWidgets Concurrent Network Xml) | `find_package` | yes |
| nlohmann/json 3.11.3 | FetchContent | yes |
| open62541 v1.4.16 (OPC UA) | FetchContent, static; needs Python 3 at configure | option `MOTIONSTUDIO_OPCUA` (ON) |
| MuJoCo 3.10.0 | `$ENV{HOME}/mujoco-3.10.0`, hard-coded `libmujoco.so.3.10.0` | optional (`MUJOCO_ENABLED`); without it the sim is kinematic only |
| OpenCASCADE (STEP import) | `find_path`/`find_library(TKXDESTEP)`, compile-time link of 20 `TK*` libs | optional (`OCCT_ENABLED`) |
| ffmpeg (video export) | `QStandardPaths::findExecutable("ffmpeg")` at run time | optional; PNG frames without it |

Commands on Linux, for reference: `./run.sh` (configure, build, run), tests:
`cmake -B build -DMOTIONSTUDIO_TESTS=ON && cmake --build build && ./build/MotionStudioTests`.

---

## 2. What is Linux-only today (found while writing this plan)

Each item has a phase below that fixes it.

1. **CMake**
   - MuJoCo: path from `$ENV{HOME}` (unset on Windows). The imported target
     points at `libmujoco.so.3.10.0` with no `IMPORTED_IMPLIB`, so it can't link
     on MSVC. Nothing copies `mujoco.dll` next to the exe (Windows has no rpath
     or `LD_LIBRARY_PATH`).
   - OCCT: found by `TKXDESTEP`. **OCCT 7.8+ merged the STEP toolkits**
     (`TKSTEP*`, `TKXDESTEP` became `TKDESTEP`, plus `TKDE`), so neither the find
     nor the hard-coded link list works with a current OCCT. Check the real names
     in the installed `lib` folder.
   - No MSVC flags. 104 source files hold non-ASCII text (417 string literals:
     `›`, `×`, `°`, `—`) and need `/utf-8`. `M_PI` is used in ~20 files and needs
     `_USE_MATH_DEFINES`. `tests/main.cpp` is ~5000 lines and probably needs
     `/bigobj`. `NOMINMAX` is needed once `windows.h` appears.
   - The app is not `WIN32_EXECUTABLE`, so a console window would open with it.
     It has no `.ico` and no version resource.
2. **`run.sh`, `api/cpp/tests/run.sh`, `packaging/build-deb.sh`** are bash. The
   `packaging/` folder is gitignored, so don't put Windows packaging there.
3. **HiDPI viewport bug.** `Viewport::resizeGL` (`src/viewport/Viewport.cpp:448`)
   and `paintGL` (`:558`, `:567`, `:625`) call `glViewport(0,0,w,h)` with
   *logical* pixels. At Windows' usual 125/150/200% scaling the scene draws into
   the lower-left part of the view. `devicePixelRatio` is used only in
   `Theme.cpp` and `TimelineBar.cpp`. Picking, overlays and the export FBO all
   need checking.
4. **Wide lines.** `glLineWidth(1.5/2.5)` (`Viewport.cpp:1033`, `:1189`, `:1200`)
   isn't guaranteed in a core profile. Mesa does it; some Windows drivers (AMD,
   Intel) clamp to 1 or raise `GL_INVALID_VALUE`.
5. **Simulation pacing.** `SimulationEngine` (`src/physics/SimulationEngine.cpp:13`)
   runs one scan per 16 ms `QTimer` tick with the default *coarse* timer. On
   Windows that lands on the 15.6 ms system tick, often 31 ms, so "1×" runs
   slower than real time. The OPC UA server timer is already `PreciseTimer`;
   `OpcUaClient` (`start(10)`) is not.
6. **`localhost` is IPv6 first on Windows.** The API, Modbus and OPC UA servers
   listen on `QHostAddress::LocalHost` (IPv4 only). The clients default to
   `"localhost"`: Python `client.py:24`, C++ `motionstudio.hpp:35`, Kotlin
   `MotionStudio.kt:597`, and the OPC UA panel `opc.tcp://localhost:4840`. On
   Windows `localhost` resolves to `::1` first, and a refused TCP connect is
   retried for about **2 s** before falling back to IPv4. So every connect is
   2 s late.
7. **Port sharing.** `OpcUaServer::start` (`src/io/OpcUaServer.cpp:277`) relies
   on Linux `SO_REUSEPORT` semantics and probes with a `QTcpServer` first. On
   Windows, `SO_REUSEADDR` lets a second socket steal a bound port. Verify that
   a second server on a taken port fails cleanly.
8. **Title bar.** The app has its own dark/light theme (`View › Theme`), but the
   native Windows title bar follows the *system* setting. A dark app gets a
   white title bar.
9. **Hybrid-GPU laptops** will run the viewport on the integrated GPU unless the
   exe exports `NvOptimusEnablement` / `AmdPowerXpressRequestHighPerformance`.
10. **STEP import messages:** `MainWindow::importStepFile`
    (`src/MainWindow.cpp:1069`) says "Install the libocct-*-dev packages and
    rebuild". The API says "built without STEP import (OpenCASCADE)"
    (`src/io/ApiScene.cpp:570`). On Windows the user must instead be able to
    **download and install OCCT from inside the app** (§7–§9).
11. **ffmpeg** is "install it yourself" (`src/ui/TimelineBar.cpp:117–129`).
    That's fine on Linux, but on Windows practically nobody has it.
12. **API library tests** look for `build/motionstudio-server` with no `.exe`:
    Python `tests/test_live.py:23`, Kotlin `build.gradle.kts:37`, C++
    `tests/run.sh:6`. Python reads the server's output with `text=True`, which
    means cp1252 on Windows, but the server prints UTF-8.
13. **Console output:** `motionstudio-server` prints UTF-8 (`fputs`, `src/server/main.cpp:22`).
    A Windows console shows mojibake unless the code page is set to UTF-8.
14. **Docs and in-app text:**
    - The README and USAGE give `./run.sh` and `LD_LIBRARY_PATH` commands.
    - Help `io.md:11` says port 502 needs admin rights "on Linux".
    - The API dialog's quick start says `pip install`; on Windows it's
      `py -m pip install`.
15. **SVG icons.** The UI icons are SVGs tinted at paint time, which needs Qt's
    SVG icon engine. The app doesn't link `Qt6::Svg`, so `windeployqt` may leave
    out `iconengines/qsvgicon.dll` and `imageformats/qsvg.dll`. The result would
    be a UI with no icons.

Already fine (no work expected, but verify):
- `QSettings("MotionStudio","MotionStudio")` goes to the registry.
- `QStandardPaths`, and the STEP healing resource (`StepImporter.cpp:460`
  writes to the cache folder and sets `CSF_STEPDefaults` with native
  separators).
- STEP paths are passed to OCCT as UTF-8 (`StepImporter.cpp:503`); OCCT
  converts UTF-8 to wide on Windows.
- The C++ API library already has a Winsock branch (`api/cpp/src/motionstudio.cpp:14`),
  never compiled.
- `api/kotlin/gradlew.bat` exists.

---

## 3. Phase 0: developer setup on the laptop

Ask the owner before installing anything. Suggested set:

- [x] Visual Studio 2022 Build Tools (or Community) with the **Desktop
      development with C++** workload (MSVC v143, Windows 11 SDK). Use the
      **x64 Native Tools / Developer PowerShell** for every build.
- [x] CMake ≥ 3.21 and Ninja. Both come with VS; check with `cmake --version`
      and `ninja --version`.
- [x] Git for Windows, set up like plm-center on this laptop:
      `git config --global core.autocrlf input` and
      `git config --global core.longpaths true`. `.gitattributes` (commit
      `0a028f6`) pins the line endings that matter. Clone to a **short path
      outside OneDrive**, e.g. `D:\MotionStudio`: build output inside OneDrive
      is slow and causes file-locking errors.
- [x] Python 3.11+ from python.org, ticking "Add to PATH" (open62541 needs it
      at configure; the API tests need it).
- [x] **Qt 6.11.3 is already installed under `D:\Qt`.** Find the MSVC kit
      folder (most likely `D:\Qt\6.11.3\msvc2022_64`; check it contains
      `bin\qmake.exe` and `lib\cmake\Qt6\Qt6Config.cmake`) and use it
      everywhere: `CMAKE_PREFIX_PATH`, `scripts\win\build\run.ps1`,
      `scripts\win\package\package.ps1`. Don't
      hard-code it in committed files. Read it from an env var
      (`MS_QT_DIR`, defaulting to `D:\Qt\6.11.3\msvc2022_64` only in the
      local, uncommitted `CMakeUserPresets.json`).
  - [x] Check the kit is the **MSVC x64** one, not MinGW or ARM64. If only a
        MinGW kit is there, stop and ask the owner to add the MSVC 2022 64-bit
        component with the Qt Maintenance Tool (`D:\Qt\MaintenanceTool.exe`).
  - [x] Check that **Qt SVG** is installed (`D:\Qt\6.11.3\msvc2022_64\lib\cmake\Qt6Svg`);
        it's needed at run time (§2.15). If missing, ask the owner to add it
        with the Maintenance Tool.
  - [x] Qt's own CMake and Ninja under `D:\Qt\Tools\` work too, if VS's
        aren't on PATH.
- [x] MuJoCo 3.10.0 for Windows (`mujoco-3.10.0-windows-x86_64.zip` from
      github.com/google-deepmind/mujoco/releases), extracted to
      `%USERPROFILE%\mujoco-3.10.0`. It has `bin\mujoco.dll`, `lib\mujoco.lib`
      and `include\`.
- [x] **OpenCASCADE 7.9.3 is already installed at `D:\occt\7.9.3`.**
      The owner's plm-center project put it there with its `get-occt.ps1`
      (official prebuilt release, vc14-64). The layout is
      `inc\` (headers), `lib\` (import libraries), `bin\` (OCCT plus third-party
      DLLs), the licence texts and `VERSION.txt`, and the original download in
      `_download\`.
  - [x] Check it's there: `D:\occt\7.9.3\inc\Standard.hxx`,
        `D:\occt\7.9.3\lib\TKDESTEP.lib`, `D:\occt\7.9.3\bin\TKernel.dll`.
        **Reuse this folder; don't download or build OCCT again.** plm-center
        uses the same copy, so never modify or delete files in it.
  - [ ] Do Phases 1–3 without OCCT first (`-DMOTIONSTUDIO_STEP=OFF` or by
        pointing `MS_OCCT_DIR` at nothing), then turn it on for Phase 4.
  - People without it follow §8a (the script and the manual steps).
- [x] JDK 17+ for the Kotlin library tests (optional, Phase 10).

Write the exact versions you used into §13 (Versions used).

---

## 4. Phase 1: build with MSVC

Goal: `MotionStudio.exe`, `motionstudio-server.exe` and `MotionStudioTests.exe`
build with Ninja + MSVC, and all tests pass, without OCCT at first.

- [x] **`CMakePresets.json`** (committed). Two presets:
  - `windows-release`: Ninja, `RelWithDebInfo`, `build/` (single-config, so the
    outputs stay at `build\MotionStudio.exe` where the API tests expect them);
    cache `CMAKE_PREFIX_PATH` from the env var `MS_QT_DIR` (on this laptop
    `D:\Qt\6.11.3\msvc2022_64`, set in an uncommitted
    `CMakeUserPresets.json`; add that file to `.gitignore`).
  - `linux-release`: mirrors `run.sh`.

  Keep presets optional: plain `cmake -B build` must keep working on Linux.
- [x] **MSVC flags** in `CMakeLists.txt` under `if(MSVC)`, applied to our
      targets only (not to open62541, which has its own flags):
      `/utf-8`, `/bigobj` (at least for the tests), `/permissive-`, `/Zc:__cplusplus`
      (Qt usually adds the last two), and `/MP` is unnecessary with Ninja.
      Definitions: `_USE_MATH_DEFINES`, `NOMINMAX`, `WIN32_LEAN_AND_MEAN`,
      `_CRT_SECURE_NO_WARNINGS`.
- [x] **MuJoCo on Windows**:
  - Default `MUJOCO_ROOT` to `$ENV{USERPROFILE}/mujoco-3.10.0` when `WIN32`
    (keep `$ENV{HOME}` on Linux; honour the `MUJOCO_ROOT` env var on both, as
    CLAUDE.md promises).
  - Imported target: `IMPORTED_LOCATION` = `bin/mujoco.dll`,
    `IMPORTED_IMPLIB` = `lib/mujoco.lib`.
  - A `POST_BUILD` step (or `$<TARGET_RUNTIME_DLLS:…>` with CMake ≥ 3.21) that
    copies `mujoco.dll` next to all three executables.
  - Linux keeps the `.so` path.
- [x] **OCCT find** (prepares Phase 4), in `cmake/FindOcct.cmake` or inline,
      in this order:
  1. **Windows layout from `get-occt.ps1`** (§8a): `$ENV{MS_OCCT_DIR}`, else
     `D:/occt/7.9.3`, holding `inc/Standard.hxx` and `lib/TKernel.lib`. This
     layout has no CMake config files: include `inc/`, link from `lib/`, read
     the version from `inc/Standard_Version.hxx` (`OCC_VERSION_COMPLETE`).
  2. `find_package(OpenCASCADE CONFIG QUIET)` (vcpkg, self-built installs).
  3. Today's `find_path`/`find_library` (Debian/Ubuntu packages).

  Pick the toolkit list by what exists, like plm-center's `occt.pri`: if
  `TKDESTEP` exists (OCCT ≥ 7.8, e.g. 7.9.3) use `TKDE TKDESTEP`, otherwise
  today's `TKSTEPBase TKSTEPAttr TKSTEP209 TKSTEP TKXDESTEP` (7.6.3 on Linux).
  The XCAF reader in 7.9 also needs `TKVCAF`, `TKService` and `TKV3d` at link
  time; let the linker errors confirm the exact list. Mark OCCT's headers
  as external (`/external:I … /external:W0` on MSVC, `SYSTEM` includes in
  CMake) so their warnings don't drown ours. When OCCT isn't found, print one
  line that names the fix: "OpenCASCADE not found: STEP import is off. Set
  MS_OCCT_DIR to an OCCT 7.9.3 folder (README: Building on Windows →
  OpenCASCADE)."
  Linux with 7.6.3 must still find it exactly as before.
- [x] **App executable**:
  - `WIN32_EXECUTABLE ON` for `MotionStudio` only. The server and tests stay
    console programs.
  - Add `resources/windows/MotionStudio.rc` with the icon and VERSIONINFO.
  - Make `resources/windows/MotionStudio.ico` from `icon-1024x1024.png`
    (16, 24, 32, 48, 64, 128, 256 px). Generate it once with Qt, a small script
    or ImageMagick, and commit the `.ico`.
- [x] Build and fix compile errors. Expect:
  - `M_PI`, `/utf-8` problems.
  - `min`/`max` macro clashes.
  - GCC-only extensions: VLAs, `__builtin_*`, designated initializers in the
    wrong order, `long` being 32-bit on Windows (check `qint64`/`size_t` mixes),
    implicit `<cstdint>`/`<array>`/`<numeric>` includes that GCC tolerated.
  - Missing `#include <algorithm>` / `<functional>`.

  Fix each in the portable way; never `#ifdef` a GCC/MSVC difference that a
  standard include fixes.
- [x] The **open62541** FetchContent build with MSVC: it should just work (it
      picks the `win32` architecture and links `ws2_32`/`iphlpapi` itself). If
      Python isn't found, pass `-DPython3_EXECUTABLE=`.
- [x] Run the tests (`build\MotionStudioTests.exe`). Fix real failures. Some
      floating-point checks may sit right at their tolerance on MSVC; loosen a
      tolerance only after confirming the result is right, and say so in the
      commit.
- [x] Check that the Linux build is unchanged (the owner can run `./run.sh` and
      the tests on Linux; ask them).

Commits, e.g.: "Build with MSVC on Windows", "Find MuJoCo on Windows and copy
its DLL next to the programs", "Find OpenCASCADE 7.8+ through its CMake
config", "Windows app icon and version info".

---

## 5. Phase 2: dev loop on Windows

- [x] `scripts\win\build\run.ps1` (and a tiny `run.bat` next to it that
      calls it, so a double-click works). It configures with the preset, builds
      and runs `build\MotionStudio.exe` with arguments passed through. It sets
      up the MSVC environment itself (`vswhere` → `Launch-VsDevShell.ps1`), so
      it works from any terminal. It puts Qt's `bin` on `PATH` for the session
      only, so the dev build runs without `windeployqt`.
- [x] `scripts\win\build\build.ps1` (build only, `-Release`/`-Debug`) and
      `scripts\win\test\test.ps1` (build, then run `MotionStudioTests.exe`
      with an optional name filter; exit code = the tests').
- [ ] Optional: a `deploy-dev` CMake target that runs `windeployqt` on `build\`,
      so the exe starts from Explorer.
- [x] README: a **Building on Windows** section (prerequisites from Phase 0,
      then the plain `cmake --preset …` / `cmake --build …` / run / test
      commands, since the scripts aren't committed).

---

## 6. Phase 3: Windows runtime fixes

Each item is its own commit. Where the owner must look, give them a click list.

- [x] **HiDPI viewport.** Use `width() * devicePixelRatioF()` (rounded) for
      every `glViewport`, every FBO size and every `glReadPixels`/pick buffer.
      Keep mouse → ray conversion in logical coordinates, consistent with
      `Camera::ray()`. QPainter overlays stay logical. Check:
  - the grid and scene fill the whole view at 100/125/150/175/200%;
  - picking hits what is under the cursor;
  - the gizmo drag, the ViewCube clicks, Measure and Assemble picks, floor
    picking (Walk route) and the section view;
  - the edge buttons' positions;
  - the `renderImage` export size.

  Linux at scale 1 must look identical.
- [x] **Line widths.** Query `GL_ALIASED_LINE_WIDTH_RANGE` once. When wide lines
      aren't supported, clamp instead of erroring, or draw thick overlays
      (selected joint, gizmo) as screen-aligned quads. Check with
      `glGetError()` in a debug build on the laptop's GPU.
- [x] **OpenGL context check.** After `initializeGL`, if the context is below
      3.3 core (old Intel drivers, RDP sessions, VMs), show a clear message
      instead of a black or crashing viewport. Ship `opengl32sw.dll` (Mesa
      llvmpipe, deployed by `windeployqt`). Offer a "Use software rendering"
      choice: QSettings `viewport/softwareGL`, applied at the next start through
      `Qt::AA_UseSoftwareOpenGL` before `QApplication` is built. Log
      `GL_RENDERER` in Help › About.
- [x] **Discrete GPU** on hybrid laptops. In `src/main.cpp` under `Q_OS_WIN`:
      `extern "C" { __declspec(dllexport) unsigned long NvOptimusEnablement = 1;
      __declspec(dllexport) int AmdPowerXpressRequestHighPerformance = 1; }`.
- [x] **Simulation pacing.** Make `SimulationEngine::m_timer` a
      `Qt::PreciseTimer`. Better still, pace by a `QElapsedTimer`: run as many
      fixed `kDt` scans as wall time × speed asks for, capped as today
      (`n < 64`), so 1× is real time whatever the tick jitter. Results must stay
      deterministic: the scans still use fixed dt. Also `OpcUaClient`'s 10 ms
      timer. Test: 10 s of simulated time take 10 s ± 2% at 1×.
- [x] **Localhost 2-second delay.** When a server binds to localhost, also
      listen on `::1`: a second `QTcpServer` on `QHostAddress::LocalHostIPv6`
      (API, Modbus), and for OPC UA check what open62541 binds for `localhost`.
      Failure of the IPv6 listener must not fail the start (machines without
      IPv6). This fixes all library versions already published. Test: a client
      connecting to `localhost` connects in < 100 ms. Optionally also default
      the libraries to `127.0.0.1` in their next release.
- [x] **Port already taken.** Starting a second API / Modbus / OPC UA server on
      a port in use must fail with a clear message on Windows. Test it with two
      app instances, and with `motionstudio-server` plus the app. If
      `QTcpServer` or open62541 shares the port, set `SO_EXCLUSIVEADDRUSE`
      (via `QAbstractSocket::DontShareAddress` for Qt).
- [x] **Windows Firewall.** Binding to "All network interfaces" makes Windows
      ask the first time. Say so in the server dialogs' hint text (Robot API,
      Modbus, OPC UA) when `Q_OS_WIN`, and in help `io.md`/`opcua.md`/`api.md`.
      Fix the "port 502 needs admin on Linux" line: Windows doesn't need it.
- [x] **Dark title bar** follows the app theme. Under `Q_OS_WIN`, set
      `DwmSetWindowAttribute(hwnd, DWMWA_USE_IMMERSIVE_DARK_MODE /*20*/, …)` on
      every top-level window: an application event filter on `QEvent::Show`
      for windows, plus re-apply on `Theme::notifier()->changed`. Link
      `dwmapi`. Floating docks and dialogs too. First try the Qt way instead:
      Qt ≥ 6.8 has `QGuiApplication::styleHints()->setColorScheme(Qt::ColorScheme::Dark/Light)`,
      which also sets the Windows title bar. Call it from `Theme::apply` behind
      `QT_VERSION_CHECK(6, 8, 0)`, and keep the DWM call only if it isn't
      enough. Check that it doesn't fight the Fusion palette that `Theme`
      sets.
- [x] **Server console.** In `motionstudio-server`'s `main` under `Q_OS_WIN`,
      `SetConsoleOutputCP(CP_UTF8)`, so `›`/`×` print correctly.
- [x] **Paths.** Test projects and STEP files in folders with spaces and
      non-ASCII names (`C:\Users\Zähid\OneDrive\Dokumente\…`): open/save, Insert
      Component, Import STEP, CSV takes, video export. Projects saved on Linux
      must open on Windows and the other way round.
- [x] **Window and app identity.**
  - `SetCurrentProcessExplicitAppUserModelID(L"MotionStudio.MotionStudio")`
    so pinned taskbar icons group correctly.
  - The `setDesktopFileName` call is harmless.
  - Opening a `.mstudio` or `.step` given as `argv[1]` already works
    (`src/main.cpp`). Check paths with spaces from Explorer.
- [x] **Keyboard.** The app uses a custom menu widget (`m_menuBar`). Check that
      Alt and Alt+letter open menus on Windows, and that Alt+V (Hide/Show) and
      Alt+W (View menu) don't fight Windows' own shortcuts.
- [x] **Fonts and theme.** The bundled Plus Jakarta Sans should render the same
      (check hinting at 125%). Check the light theme too.

---

## 7. Phase 4: STEP import as a plugin that is loaded at run time

**Why:** today OCCT is linked into the core at compile time, so an app built
with it won't even start if the OCCT DLLs are missing. On Windows OCCT must be
**optional at run time**:
- the installer stays small;
- the app starts without OCCT;
- the user can install OCCT from inside the app and import immediately,
  without restarting.

**Design (implement this):**

- [x] Split `src/import/StepImporter.cpp`:
  - **Core** (always built): `Part`, `Progress`, `Estimator`, `applyUpAxis`,
    `addToScene`, `cancelledMessage`, and a backend loader.
  - **OCCT code** (the `#ifdef OCCT_ENABLED` part: the reader, meshing,
    Delabella, healing resource, `Indicator`) moves to
    `src/import/occt/StepOcct.cpp`.
- [x] CMake option `MOTIONSTUDIO_STEP_PLUGIN`: **ON by default on Windows, OFF on
      Linux**.
  - OFF: `StepOcct.cpp` is compiled into `MotionStudioCore` with OCCT linked,
    exactly as today. Linux is unchanged.
  - ON: it becomes a shared library `MotionStudioStep.dll` that links OCCT and
    Qt Core/Gui (same Qt, same compiler) and exports one C function:
    ```cpp
    extern "C" __declspec(dllexport) const MsStepPlugin* msStepPlugin();
    struct MsStepPlugin {
        int abi;                       // bump when this struct or Part changes
        const char* occtVersion;       // OCC_VERSION_COMPLETE it was built with
        bool (*importFile)(const QString&, StepImporter::Part&, QString&,
                           const StepImporter::ProgressFn&);
    };
    ```
    Passing Qt/STL types across is fine because the plugin and the app are
    always built together with the same toolchain and Qt.
  - The core's `MotionStudioCore` must **not** link OCCT when the plugin is ON.
    Ship the plugin DLL next to the exe; it is small.
- [x] **Loader** (`src/import/StepBackend.{h,cpp}`, core):
  - `StepBackend::status()` returns `{ state, occtVersion, occtDir, message }`,
    with states `BuiltIn` (Linux, compiled in), `Ready`, `NotInstalled`,
    `Broken` (files missing or wrong version) and `NoPlugin` (built without
    STEP).
  - `StepBackend::load()` is called on the main thread, once and again after an
    install.
  - On Windows: find the OCCT `bin` folder (order below). Then
    `SetDefaultDllDirectories(LOAD_LIBRARY_SEARCH_DEFAULT_DIRS | LOAD_LIBRARY_SEARCH_USER_DIRS)`,
    `AddDllDirectory(occtBin)`, and
    `LoadLibraryExW(<exe dir>\MotionStudioStep.dll, nullptr, LOAD_LIBRARY_SEARCH_DEFAULT_DIRS | LOAD_LIBRARY_SEARCH_USER_DIRS | LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR)`.
  - On error 126 (module not found), name which `TK*.dll` is missing by
    checking the runtime pack's manifest list. On 127 (procedure not found),
    report "OpenCASCADE version mismatch". Check `abi` and compare `occtVersion`
    with the installed manifest.
  - Never crash on a bad install: every failure becomes a `Broken` status with
    a human message.
  - `StepImporter::available()` and `importFile()` delegate to the backend.
    Keep their signatures so `MainWindow`, `ApiScene` and the tests keep
    working.
- [x] **Where OCCT is looked for**, in order:
  1. QSettings `occt/dir` (chosen by the user: "Use an existing installation").
  2. `<exe dir>\occt\bin` (bundled by the full installer, §10).
  3. The per-user components folder
     `QStandardPaths::writableLocation(GenericDataLocation)/MotionStudio/components/occt/<version>/bin`
     (not `AppLocalDataLocation`, which differs for `motionstudio-server`)
     (`%LOCALAPPDATA%\MotionStudio\MotionStudio\components\occt\…`; check the
     exact folder Qt gives), where the in-app installer puts it.
  4. Dev builds only: the OCCT `bin` folder CMake found (`MS_DEV_OCCT_BIN`
     compile definition, e.g. `D:\occt\7.9.3\bin`), so the dev build works
     without installing. Setting `MS_NO_DEV_OCCT=1` skips this location, so
     the "not installed" path and the in-app installer can be tested on the
     dev machine. **Don't copy OCCT DLLs next to the dev exe** the way
     plm-center's `compile.bat` does. Here that would hide the not-installed
     state.

  "Use an existing installation…" accepts three layouts. For each, add every
  folder that holds DLLs with `AddDllDirectory`:
  - a MotionStudio runtime pack (`bin\`);
  - a `get-occt.ps1` folder (`bin\`, e.g. `D:\occt\7.9.3`);
  - an **extracted official OCCT release zip**: `opencascade-7.9.3-vc14-64\win64\vc14\bin`
    plus the third-party DLL folders under `3rdparty-vc14-64\…\bin`.
- [x] Debug builds: OCCT's DLLs are Release builds. A Debug MotionStudio can
      still use them, because OCCT's API passes only its own types (handles,
      `TCollection_*`) across the DLL boundary; plm-center verified this on
      this laptop. Keep it that way in `StepOcct.cpp`: never hand an STL
      container or Qt type to an OCCT call. The normal dev build is still
      `RelWithDebInfo`.
- [x] Tests: on Windows the STEP test still builds its fixture with `TKPrim`
      directly (tests may link OCCT). Add a test that `StepBackend` reports
      `NotInstalled` (not a crash) when pointed at an empty folder, and
      `Broken` with a missing DLL.

Commits: "Load STEP import from a plugin when OpenCASCADE is optional",
"Report why STEP import is unavailable", ….

---

## 8. Phase 5: OpenCASCADE 7.9.3, for developers and for users

**Pinned version: OCCT 7.9.3**, the official prebuilt Windows release
(`vc14-64`, Release DLLs, works with MSVC v143). It's the same as
`D:\occt\7.9.3` and plm-center. Don't build OCCT from source and don't change
the version without asking the owner.

Where it comes from: the GitHub release of Open-Cascade-SAS/OCCT, tag
`V7_9_3`, asset `opencascade-7.9.3-vc14-64-combined.zip` (~250 MB). That zip
holds the OCCT headers, libs and DLLs plus a `3rdparty-vc14-64` folder.

### 8a. Developers: `scripts/win/occt/get-occt.ps1` and the manual steps

- [x] Port plm-center's `scripts\win\get-occt.ps1` (at
      `~/QT_PROJECTS/plm-center/scripts/win/get-occt.ps1` on the Linux machine;
      ask the owner to copy it over if it isn't on the laptop) to
      `scripts\win\occt\get-occt.ps1` (gitignored, see §0), plus a
      `get-occt.bat` wrapper next to it that runs it
      with `-ExecutionPolicy Bypass`. Same behaviour:
  - `-Dir` (default `D:\occt\7.9.3` if drive D: exists, else
    `%LOCALAPPDATA%\occt\7.9.3`) and `-Version 7.9.3`;
  - downloads the release zip into `<Dir>\_download` (kept, so a second run
    doesn't download again) via a `.part` file;
  - **checks its SHA-256** against the value pinned in the script (take it
    from the owner's existing `D:\occt\7.9.3\_download\opencascade-7.9.3-vc14-64-combined.zip`);
  - unpacks only `inc\`, `lib\`, `bin\` (OCCT DLLs plus the third-party DLLs
    OCCT loads: tbb, jemalloc, freetype, FreeImage, ffmpeg, openvr), the
    licence texts and `data\step`; writes `VERSION.txt`;
  - if `<Dir>` already holds a valid 7.9.3, says so and does nothing.
- [x] **Manual steps.** The script isn't committed, so for everyone else
      these steps *are* the guide. They go in the README (Building on Windows
      → OpenCASCADE), written step by step:
  1. Open https://github.com/Open-Cascade-SAS/OCCT/releases/tag/V7_9_3.
  2. Download `opencascade-7.9.3-vc14-64-combined.zip`.
  3. Extract it anywhere outside OneDrive, e.g. `D:\occt-7.9.3-official`.
  4. Set `MS_OCCT_DIR` to the extracted `opencascade-7.9.3-vc14-64` folder.
     CMake must accept the official layout too: `inc\`, `win64\vc14\lib\`,
     `win64\vc14\bin\`, plus `..\3rdparty-vc14-64\*\bin` for the DLLs.
  5. Delete `build\` (or `CMakeCache.txt`) and configure again. The configure
     output must say "OpenCASCADE 7.9.3 found".
  6. If it says "not found", list the three files CMake looks for, so the
     reader can compare.
- [x] Also note **vcpkg** (`vcpkg install opencascade:x64-windows`) as an
      alternative for people who already use it. It's found through
      `find_package(OpenCASCADE CONFIG)`; mention it, but don't make it the main
      route.

### 8b. The runtime DLL list

- [x] `cmake/occt-runtime.txt` (committed, because the app compiles it in
      for source B and CMake reads it): the DLLs `MotionStudioStep.dll` needs at run
      time, one per line. Find them with `dumpbin /dependents`, recursively,
      starting from the plugin, stopping at system and CRT DLLs.
      plm-center's list (`packaging/occt-runtime.txt`) is a good starting point.
      For STEP via XCAF in 7.9.3 that is about 20 `TK*.dll` (including `TKDE`,
      `TKDESTEP`, `TKVCAF`, `TKService` and `TKV3d`) plus `tbb12.dll`,
      `jemalloc.dll`, `freetype.dll`, `FreeImage.dll`, `avcodec-57.dll`,
      `avformat-57.dll`, `avutil-55.dll`, `swscale-4.dll` and `openvr_api.dll`.
      `TKService` imports the last ones at load time even though STEP import
      never calls them. `FreeImage.dll` also needs `VCOMP140.DLL` (the MSVC
      OpenMP runtime): ship it with the app (§10). Drop what plm-center needs
      but MotionStudio doesn't (e.g. `TKDEIGES`, `TKHLR`, `TKBO` if unused).
      Verify by loading the plugin with only the listed DLLs in a scratch
      folder.
- [x] Licence texts for every DLL on the list, collected into
      `windows/licenses/` (committed):
  - OCCT LGPL-2.1 + exception;
  - FreeImage, FreeType, oneTBB and jemalloc from the zip's `3rdparty-vc14-64`;
  - OpenVR (BSD);
  - FFmpeg (LGPL 2.1 build: check the licence string in `avutil-55.dll`).

  Write a `THIRD_PARTY_NOTICES.txt` listing each library with version, licence
  and DLLs. plm-center's `packaging/licenses/THIRD_PARTY_NOTICES.txt` has done
  exactly this for the same OCCT.

### 8c. The runtime pack (what the app downloads)

- [x] `scripts\win\occt\make-occt-runtime.ps1` takes the DLLs on `cmake/occt-runtime.txt`
      from the 7.9.3 folder and zips them as `bin\*.dll`, plus the licence
      texts and a `manifest.json`:
      ```json
      { "component": "occt", "version": "7.9.3", "pack": 1, "arch": "x64",
        "files": [ { "name": "bin/TKernel.dll", "sha256": "…" } ] }
      ```
      Output: `windows\dist\occt-runtime-7.9.3-win64-p1.zip`, with its size
      and SHA-256 printed. Expect roughly 95 MB of DLLs, a ~35–45 MB zip.
- [x] **Two download sources**, both pinned in `cmake/OcctRuntime.cmake`
      (URL, SHA-256, size; turned into a generated header):
  - **A. MotionStudio runtime pack** (preferred: about 40 MB). Hosted as an
    asset on a GitHub Release of the MotionStudio repo, tag e.g.
    `occt-runtime-7.9.3-p1`. **You don't upload it.** Build it, then give the
    owner step-by-step upload instructions and the hash to paste into
    `cmake/OcctRuntime.cmake`. Until it's published, its URL stays empty and
    the app uses source B.
  - **B. Official OCCT release zip** (fallback; works from day one with no
    hosting). The app downloads `opencascade-7.9.3-vc14-64-combined.zip`
    (~250 MB) from Open-Cascade-SAS/OCCT, checks its pinned SHA-256, and
    **extracts only the DLLs on `occt-runtime.txt`** plus the licence texts
    into the same components layout as a pack. It then deletes the zip. The
    dialog must say "about 250 MB" for this source.

  QSettings `occt/downloadUrl` can override either URL (mirrors, company
  networks); the hash check always applies.
- [ ] Optional later (ask the owner first): a self-built minimal OCCT
      without visualization, which would drop TKService and the FreeImage,
      ffmpeg and OpenVR DLLs (pack ~20 MB). Not part of this port.
- [ ] Licence: OCCT is LGPL-2.1 with an exception. Dynamic linking and
      downloading unmodified DLLs is fine. The dialog shows the licences
      (§9b), and the README credits OCCT next to MuJoCo and open62541.

---

## 9. Phase 6 + 7: in-app OCCT install helpers

### 9a. Core: `ComponentManager` (no widgets, `src/io/` or `src/import/`)

Generic, so ffmpeg can reuse it (Phase 9). One component description:
`{ id, title, version, url, sha256, size, licenceFiles, requiredFiles }`.

- [x] `detect(id)` returns the same states as `StepBackend` for OCCT. Validate
      `manifest.json` and that every listed file exists. Hash checking of every
      DLL is optional: do it only at install time and on **Repair**, not at
      every start, because it's slow.
- [x] `install(id)`:
  - downloads with `QNetworkAccessManager`, with
    `QNetworkProxyFactory::setUseSystemConfiguration(true)` (company proxies)
    and redirects followed (GitHub release assets redirect);
  - streams to `<components>\occt\.download\<file>.part`;
  - reports progress (bytes, total, speed, time left);
  - can be cancelled; resumes with `Range` if the `.part` exists and the server
    supports it;
  - verifies SHA-256 (`QCryptographicHash::Sha256`, computed while
    downloading);
  - extracts into `<components>\occt\<version>.tmp\`, then renames it to
    `<version>\` (atomic, so a half-extracted folder never counts as
    installed);
  - writes `installed.json` (version, date, source URL);
  - signals `progress(stage, done, total)`, `finished(ok, message)`.

  Stages: Downloading → Verifying → Extracting → Checking (load the plugin).
- [x] **Zip extraction:** Qt has no public zip API. Vendor **miniz** (MIT,
      single `.c`/`.h`) under `third_party/miniz/` or FetchContent it. Don't
      shell out to `tar.exe`. Reject entries with `..` or absolute paths (zip
      slip).
- [x] Errors, each with a clear message and the folder it concerns:
  - no network or DNS failure;
  - proxy needs authentication;
  - TLS not available (the `qschannelbackend` TLS plugin wasn't deployed:
    check in Phase 8);
  - HTTP 404 (wrong URL: "the download link is out of date");
  - hash mismatch (delete the file and offer Retry);
  - disk full;
  - access denied or file locked (antivirus scanning freshly extracted DLLs:
    retry the rename a few times with a short delay);
  - path too long.
- [x] `uninstall(id)`: unload first. A loaded DLL can't be deleted on Windows,
      so if the plugin is loaded, schedule the deletion for the next start
      (QSettings `components/pendingRemoval`) and say so.
- [x] `useExisting(id, dir)`: validate a user folder that holds the OCCT DLLs,
      of the same version as the plugin (the manifest, or `TKernel.dll`'s file
      version resource via `GetFileVersionInfoW`). Then store `occt/dir`. Warn
      clearly if the version differs ("built for 7.9.3, this folder has 7.6.3:
      STEP import may not load").
- [x] Tests (headless):
  - `ComponentManager` installs from a local `file://` zip made in the test,
    with its hash;
  - rejects a bad hash;
  - rejects zip slip;
  - reports `NotInstalled`/`Ready`/`Broken` correctly;
  - extracts atomically (kill midway, then the state is `NotInstalled`).

  No network in tests.

### 9b. UI (`src/ui/StepSupportDialog.{h,cpp}`)

Follow the theme rules: object names and properties, no `setStyleSheet`,
`Theme::icon` with Lucide SVGs (add any new icon to `resources/icons` and
`resources.qrc`).

- [x] **Tools › STEP Import Support…** (and a link from Help › About) opens one
      dialog that shows the current state:
  - **Ready**: "STEP import is ready: OpenCASCADE 7.9.3, installed in …"
    Buttons: [Open folder] [Check files] [Remove].
  - **Built in** (Linux): "STEP import is built in (OpenCASCADE 7.6.3 from the
    system)." No buttons.
  - **Not installed**: one sentence on what OCCT is and why it's needed, the
    download size, the licence (summary plus a "View licence" link), and the
    install folder. Buttons: [Download and install] [Use an existing
    installation…] [Close].
  - **Installing**: stage label, progress bar (MB of MB, speed, time left),
    [Cancel]. Closing the dialog cancels; ask to confirm.
  - **Failed**: the message from 9a, [Retry], [Copy details] (to clipboard),
    [Use an existing installation…].
  - **Broken**: what is wrong (missing `TKDESTEP.dll`, version mismatch),
    [Repair] (reinstall) and [Remove].
  - **No plugin** (built without STEP): explain it and show nothing else.
- [x] **Importing without OCCT.** File › Import STEP…, a `.step` dropped on the
      window, `MotionStudio.exe part.step` from Explorer, and Insert Component
      if it ever imports STEP: when `available()` is false, ask
      *"Importing STEP files needs OpenCASCADE, a free CAD kernel (NN MB
      download). Download and install it now?"* with
      [Install and import] [Cancel]. On success **carry on with the same file
      without restarting**: `StepBackend::load()` again, then
      `importStepFile(path)`. Replace the old "Install the libocct-*-dev
      packages and rebuild" box (`MainWindow.cpp:1069`). Keep the Linux wording
      for Linux builds without OCCT.
- [x] **Robot API**:
  - `scene.import` with no OCCT fails with a new error code `step_unavailable`
    (message: "STEP import needs OpenCASCADE: install it in MotionStudio under
    Tools › STEP Import Support").
  - Add the code to `api/PROTOCOL.md`, `resources/help/api.md` and the three
    libraries' error docs if they list codes.
  - `motionstudio-server` uses the same lookup (§7), so an install done in the
    app works for the server. Add `--occt <dir>` to point it elsewhere, and
    show the STEP state in `--help`/startup output.
- [x] **Help.** Update the help topics that mention STEP import (find them with
      `grep -ril step resources/help`), and add a short "STEP import support"
      section there. Help must describe the in-app installer, never a manual
      download.
- [ ] Ask the owner to run the full click list (§12, the OCCT part) on the
      laptop.

---

## 10. Phase 8: packaging and installer

Scripts go in `scripts\win\package\` (gitignored). Committed inputs (the
`.iss`, licences) go in `windows/`. Outputs go in `windows/dist/` and
`windows/stage/` (gitignored).

- [x] `scripts\win\package\package.ps1`:
  - builds `RelWithDebInfo` (or `Release`) with the preset;
  - `cmake --install` into `windows\stage\`;
  - runs `windeployqt --release --no-translations --compiler-runtime` on
    `MotionStudio.exe` and `motionstudio-server.exe`;
  - **makes sure the SVG plugins are deployed** (`iconengines\qsvgicon.dll`,
    `imageformats\qsvg.dll`, `Qt6Svg.dll`: link `Qt6::Svg` or pass windeployqt
    the module) and the **TLS backend** (`tls\qschannelbackend.dll`) for the
    OCCT download, plus `opengl32sw.dll`;
  - copies `mujoco.dll`, `MotionStudioStep.dll`, and the licence texts (Qt
    LGPL, MuJoCo Apache-2.0 + its THIRD_PARTY_NOTICES, open62541 MPL-2.0, Plus
    Jakarta Sans OFL, miniz MIT, OCCT LGPL if bundled, nlohmann MIT).

  Add `install()` rules in CMake so the stage layout comes from CMake, not the
  script.
  - Then check every import of every staged exe and DLL with
    `dumpbin /dependents`: each must be staged or in System32, else stop.
    This is what plm-center's `check-package.ps1` does.
- [x] `scripts\win\package\check-package.ps1`:
  - installs silently into a scratch folder;
  - runs `motionstudio-server.exe --help` and a STEP import with a PATH of
    Windows folders only;
  - uninstalls and checks that everything is gone.
- [x] **Installer:** Inno Setup (`windows/MotionStudio.iss`), built by
      `scripts\win\package\package.ps1` when `iscc` is found. Inno Setup 6
      is probably already installed per user for plm-center; check with
      `where iscc`.
  - Per-user install by default: `{localappdata}\Programs\MotionStudio`, no
    admin needed; an all-users option is fine.
  - Start menu entry and an optional desktop shortcut.
  - **`.mstudio` association** (HKCU `Software\Classes`, icon, "Open with",
    `"%1"` quoted); also "Open with MotionStudio" for `.step/.stp`.
  - Uninstaller. Ask whether to also remove downloaded components and
    settings, default **no**.
  - An optional task **"STEP import support (OpenCASCADE, NN MB)"** that copies
    the runtime pack's DLLs to `{app}\occt\bin` (location 2 in §7). This is the
    offline variant; the default installer leaves it out and the app offers the
    download.
- [x] **Portable zip** of the stage folder, too.
- [ ] VC++ runtime: either app-local CRT DLLs from `--compiler-runtime` or
      `vc_redist.x64.exe` run by the installer. Test on a clean Windows (a VM
      or Windows Sandbox) where no VS is installed.
- [x] Code signing: not available. Write in the README that SmartScreen will
      warn ("More info → Run anyway") until the installer is signed.
- [x] App version: one place (CMake `project(VERSION)`) feeds `main.cpp`
      (`setApplicationVersion` is hard-coded `"0.1.0"` today), the `.rc` and the
      installer.

---

## 11. Phase 9 + 10: optional extras (ask the owner before starting)

- [x] **ffmpeg as a component.** Reuse `ComponentManager`: an LGPL static
      `ffmpeg.exe` (pinned build, hash in CMake). The Export Video dialog
      (`TimelineBar.cpp:117`) offers "Download ffmpeg (NN MB) for MP4 and GIF"
      instead of "Install ffmpeg". Look in the components folder before
      `PATH`.
- [x] **API libraries on Windows:**
  - The Python/Kotlin/C++ live tests find `motionstudio-server.exe` (append
    `.exe` on Windows).
  - Python's `Popen(..., encoding="utf-8")`.
  - `scripts\win\test\api-tests.ps1` runs the three suites (Python, C++
    via its CMake, Kotlin `gradlew.bat test`) against `build\motionstudio-server.exe`.
  - Build and run the C++ library's Winsock branch for the first time.
  - Run all three suites against the Windows server.
  - API dialog quick start: `py -m pip install motionstudio-api` and `py
    example.py` on Windows (`ApiServerDialog.cpp:52`). Kotlin `gradlew.bat`.

  Release work (PyPI, Maven Central) stays with the owner. Never touch the
  credentials.
- [ ] **GitHub Actions Windows CI** (`.github/workflows/windows.yml`):
  - `windows-latest`, MSVC, Qt via `jurplel/install-qt-action`, MuJoCo zip
    cached, OCCT 7.9.3 release zip downloaded (hash checked) and cached.
    The workflow can't use the gitignored scripts, so write its steps inline;
  - build, run `MotionStudioTests.exe`, upload the installer as an artifact.

  It runs only after the owner pushes the branch. Don't push it yourself.

---

## 12. Final check (owner's click list)

Run on the laptop, and if possible on a clean Windows (VM or Windows Sandbox)
with the installed build:

- [ ] Install, start from the Start menu: no console window, icon right,
      title bar dark in the dark theme and light in the light one.
- [ ] Display scaling at 100, 125, 150 and 200%: viewport fills its area;
      picking, gizmo, ViewCube, Measure, Assemble and the section view work.
- [x] Open each template (File › Open Template…), press Play. Motion looks
      real-time at 1× (the robot cell's timings match Linux). Reset.
- [x] Physics templates (sensor & gripper cell, part flow) behave as on Linux
      (MuJoCo loaded: no "kinematic only" notice).
- [ ] Double-click a `.mstudio` in Explorer: it opens. Save to a OneDrive folder
      with a non-ASCII name and reopen.
- [ ] **OCCT**, with none installed:
  - [x] File › Import STEP… asks to install. [Install and import] shows
        progress, then the model imports **without a restart**.
  - [x] Tools › STEP Import Support shows Ready with the version and folder.
  - [x] [Remove], then importing asks again.
  - [ ] Pull the network cable mid-download: a clear error and [Retry];
        resume works.
  - [x] Delete one `TK*.dll` by hand: the state is Broken, naming the file;
        [Repair] fixes it.
  - [x] "Use an existing installation…" with a wrong folder gives a clear
        refusal.
  - [ ] Drag a `.step` onto the window with nothing installed: the same offer.
  - [x] `motionstudio-server` + Python `scene.import` without OCCT returns
        `step_unavailable`; with it, the import succeeds.
- [x] Robot API: Tools › Robot API on, the Python quick start runs from
      PowerShell; connecting is instant (no 2 s delay).
- [x] OPC UA: Tools › OPC UA Server on; Tools › OPC UA Client connects to
      `opc.tcp://localhost:4840` instantly; watch, write, Play/Pause/Reset; close
      the app while connected: no crash.
- [x] Modbus on port 502 starts without admin rights.
- [x] Export video (with the ffmpeg component if done, else PNG frames).
- [ ] Laptop on battery: the GPU used is the discrete one (Help › About shows
      `GL_RENDERER`); the app idles quietly (no busy loop when not simulating).
- [ ] Uninstall: app gone, `.mstudio` association gone; the components folder
      kept or removed as chosen.
- [x] Linux: the owner builds the branch with `./run.sh`; tests pass; STEP
      import still works with system OCCT.

---

## 13. Versions used (fill in)

| Tool / library | Version |
|---|---|
| Windows | Windows 11 Home 10.0.26300 |
| Visual Studio / MSVC toolset | VS Build Tools 2026 (18.12), MSVC 19.52 (toolset 14.52); VS Community 2026 also installed |
| CMake / Ninja | CMake 4.3.1 / Ninja 1.13.2 (both from VS 2026) |
| Qt | 6.11.3 MSVC 2022 x64, `D:\Qt\6.11.3\msvc2022_64` (with Qt SVG) |
| Python | 3.15.2 |
| MuJoCo | 3.10.0 at `D:\mujoco-3.10.0` (zip SHA-256 5d938c75…762da91c, matches the release's .sha256) |
| OCCT | 7.9.3 official prebuilt (vc14-64) at `D:\occt\7.9.3` (shared with plm-center) |
| OCCT release zip SHA-256 (source B) | `afbef3457fbc4a2bdca0608e0fe284392f51e4c2c42ccbfb9df7168d8e4eb9b3`, 258 814 881 bytes (`opencascade-7.9.3-vc14-64-combined.zip`, the owner's copy in `D:\occt\7.9.3\_download`) |
| OCCT runtime pack file, size, SHA-256 (source A) | |
| open62541 | 1.4.16 |
| Inno Setup | 6 (per user, `%LOCALAPPDATA%\Programs\Inno Setup 6`) |

## 14. Notes and decisions (append as you go)

- Laptop has **VS 2026** (MSVC 14.5x), not VS 2022. Its toolset is
  binary-compatible with v143, so Qt's `msvc2022_64` kit works with it.
- MuJoCo lives at `D:\mujoco-3.10.0` (owner's choice), not under
  `%USERPROFILE%`.
  CMake looks at the `MUJOCO_ROOT` cache variable or env var, then
  `%USERPROFILE%/mujoco-3.10.0`, then `D:/mujoco-3.10.0`. A stale cached
  `MUJOCO_ROOT` wins: `cmake -U MUJOCO_ROOT` (or delete `build/`) after moving it.
- Git: `user.*`, `core.autocrlf input` and `core.longpaths true` are set
  **repo-local** only (owner's choice). JDK on the laptop is 25.
- open62541 v1.4.16 with `UA_MULTITHREADING 0` never includes `<windows.h>`
  in `ua_util.c`, so `SecureZeroMemory` is undeclared and the link fails on
  MSVC. Fixed by force-including `cmake/open62541-win32-prelude.h` into that
  one file.
- OCCT 7.9.3 STEP import links `TKernel TKMath TKG2d TKG3d TKGeomBase TKBRep
  TKGeomAlgo TKTopAlgo TKShHealing TKMesh TKXSBase TKDE TKDESTEP TKCDF TKLCAF
  TKCAF TKVCAF TKXCAF TKService TKV3d` (+ `TKPrim` for the test fixture);
  nothing else was needed. `cmake/FindOcct.cmake` gives the target
  `occt::step` (SYSTEM includes). On Linux it tries the system packages
  before `find_package(OpenCASCADE CONFIG)`, so Debian's 7.6.3 is found the
  same way as before.
- Until Phase 4 the dev build links OCCT at compile time, so running the
  tests needs `D:\occt\7.9.3\bin` on PATH (session only; no DLLs copied).
- `windows.h` (pulled in by OCCT headers) defines `far` and `near` as empty
  macros: never use them as identifiers.
- The app sets the AppUserModelID `MotionStudio.MotionStudio`; the installer's
  Start menu shortcut must carry the same (`AppUserModelID:` in Inno's `[Icons]`).
- `localhost` connects took 2.0 s on this laptop (Python and QTcpSocket alike);
  with the `::1` twin listener (`src/io/LocalListen.h`) the API and Modbus take
  ~11 ms. open62541 already binds every address `localhost` resolves to, so
  OPC UA needed nothing (14 ms).
- Port sharing on Windows: two servers on 127.0.0.1 failed correctly, but
  127.0.0.1 + "every interface" on one port both started (Windows allows a
  specific and a wildcard bind together). `src/io/TcpListen.cpp` now makes the
  API/Modbus listening sockets natively with `SO_EXCLUSIVEADDRUSE` and hands
  them to `QTcpServer::setSocketDescriptor`. open62541 binds with
  `SO_REUSEADDR`, which an exclusive probe can't see past, so `OpcUaServer::start`
  also checks the TCP listener table (`GetTcpTable`/`GetTcp6Table`). All six
  API/OPC UA combinations of two `motionstudio-server`s now refuse with a
  message; restarting at once on the same port still works. Linux paths are
  unchanged (plain `QTcpServer::listen`; `portHasListener` is false there).
- This laptop's Autodesk Identity Manager listens on 5885 and 5886: don't
  use those ports in tests.
- Title bars follow the theme through `styleHints()->setColorScheme` (Qt ≥
  6.8, in `applyLook`, before the palette); no DWM call was needed. Checked
  dark and light, main window. Qt 6.4 builds keep the system's title bar.
- Qt 6.11's stylesheet style gives a `NoButtons` spin box a 1 px edit field,
  so its text vanishes (Properties' XYZ fields were empty). The XYZ fields
  keep their buttons and the stylesheet shrinks them to 0 (`compact="true"`).
- Line widths: the laptop's Intel UHD driver reports a 1–2047 range but
  refuses every `glLineWidth` above 1 (GL_INVALID_VALUE) in the
  forward-compatible core context Qt asks for by default, so every overlay was
  a hairline. On Windows the default format sets `DeprecatedFunctions` (no
  forward-compatible bit); wide lines then work with no GL errors.
  `Viewport::lineWidth` scales by the device pixel ratio and clamps to the
  range. Linux keeps its format: Mesa refuses wide lines the same way there,
  so its overlays are probably 1 px too (the owner can try the option).
- HiDPI checked at 125 % here: the scene fills the view, picking selects the
  object under the cursor, a ViewCube face click turns the view, edge buttons
  sit in the corners. Gizmo, Measure, Assemble and floor picks share the same
  logical-pixel `Camera::ray()` path. Not checked: 150–200 % (owner).
- OpenGL check: `Viewport::initializeGL` asks for a 3.3 core context and
  `QOpenGLFunctions_3_3_Core`; without them the view paints a message (with
  the driver's renderer and version), MainWindow warns once, and no GL call
  runs (resizeGL, renderImage, destructor guarded). Help › About shows the
  renderer. Tested with `QT_OPENGL=software`: message, no crash.
- **No software rendering option yet.** Qt 6.11's `opengl32sw.dll` is Mesa
  11.2 llvmpipe (LLVM 3.6) and gives only OpenGL 3.0, so it can't draw this
  viewport; shipping it would add 20 MB for nothing. A working fallback needs
  a current Mesa llvmpipe build (e.g. mesa-dist-win, MIT, OpenGL 4.5) as
  `opengl32sw.dll` plus the `viewport/softwareGL` → `Qt::AA_UseSoftwareOpenGL`
  switch: the owner decides (download size, licence) before Phase 8.
- Paths: test `filesInFoldersWithSpacesAndUmlauts` saves and loads a
  project, a CSV take (also one with CRLF line ends) and a STEP file (OCCT
  takes UTF-8 paths) in `Zähid Öl Dokumente ß`. The app opens
  `…\Zähid Ordner\Zelle Müller.mstudio` given as a quoted argv[1], as
  Explorer passes it; title and status bar show the name right. Double-click
  from Explorer needs the file association (Phase 8 installer). Video export
  passes paths to ffmpeg as QProcess arguments (no shell quoting).
- Keyboard checked with SendKeys: Alt+F opens File, Alt+W opens View, Alt+V
  hides the selected part (status bar says so); nothing is taken by Windows.
- Seen while testing, not Windows-specific: when the viewport was narrower
  than ~700 px, its right-hand button group (IK, Section, Lighting, Floor)
  covered Front/Top/Side. Fixed on Linux: the group shows icons only when its
  labels don't fit, and moves to a second row when even that doesn't.
- Fonts and theme at 125 %: Plus Jakarta Sans renders cleanly in both
  themes. Fixed widths laid out on Linux can be too narrow here (the
  "Dimensions" label was clipped, now measured from the font). Number fields
  follow the system locale (`1,950 m` on a German Windows) while expressions
  use `.`: Qt's default, the same on a German Linux desktop.
- STEP plugin: the OCCT code moved verbatim to `src/import/occt/StepOcct.cpp`
  (namespace `StepOcct`); `cancelledMessage()` became inline so the plugin
  needs nothing from the core. `MotionStudio.exe` and the server import no
  `TK*.dll` (dumpbin). The loader doesn't call `SetDefaultDllDirectories`:
  that would change the whole process's DLL search (Qt plugins, PATH in dev
  builds); `AddDllDirectory` plus the `LOAD_LIBRARY_SEARCH_*` flags on the
  one `LoadLibraryExW` are enough. Qt and the C++ runtime resolve to the
  modules already loaded.
- A missing DLL is named by walking the plugin's PE import table (and the
  imports of every DLL found in the OCCT folders), so no manifest list is
  needed for it; OCCT toolkits (`TK*`) only count when they're in the OCCT
  folder. The OCCT version comes from TKernel.dll's version resource.
- `OCCT_ENABLED` is now defined on the tests only (their fixtures use OCCT);
  the core uses `MS_STEP_BUILTIN` / `MS_STEP_PLUGIN`. `MOTIONSTUDIO_DEV_OCCT`
  (ON) compiles in the dev OCCT folder; packaging builds turn it off.
- Checked: `motionstudio-server` with OCCT off PATH and `MS_NO_DEV_OCCT=1`
  starts and answers "STEP import needs OpenCASCADE 7.9.3, which isn't
  installed."; with the dev OCCT (still off PATH) it loads the plugin and
  reads files; with `occt/dir` at a folder holding TKernel and TKMath only it
  says "TKBRep.dll is missing from the OpenCASCADE installation in …".
- `get-occt.ps1` ported to `scripts\win\occt\` (gitignored) with the zip's
  SHA-256 pinned; it reports an existing valid `D:\occt\7.9.3` and leaves it
  alone. `occt-deps.ps1` there regenerates the runtime list.
- `cmake/occt-runtime.txt`: 32 DLLs, 61 MB. plm-center's list minus TKBool
  and TKDEIGES (not needed by the plugin). Checked: with `occt/dir` at a
  folder holding only these, `scene.import` of OCCT's `screw.step` works.
- `windows/licenses/`: OCCT and third-party texts as in plm-center (OCCT texts
  identical to the zip's), plus MuJoCo, open62541 and Qt; versions from the
  zip's `3rdparty-vc14-64` folder names; FFmpeg 3.3.4's DLLs say "LGPL version
  2.1 or later".
- Runtime pack built by `make-occt-runtime.ps1`: 32 DLLs (60.7 MB) + 7
  licence texts + `manifest.json` → `windows\dist\occt-runtime-7.9.3-win64-p1.zip`,
  23.2 MB (smaller than the 35–45 MB guessed). Each run makes a new
  `manifest.json`, so the zip's hash changes: pin the hash of the file that
  is uploaded. `cmake/OcctRuntime.cmake` pins both sources and generates
  `build/generated/OcctRuntime.h` (versions, URLs, hashes, sizes, DLL list);
  source A's URL stays empty until the owner publishes the pack.
- Phase 6 core: `ComponentManager` (`src/io/`, WIN32 only, `MS_COMPONENTS`)
  is generic; a `Component` lists `Source`s in order (an empty URL is
  skipped, so source A takes over once its URL is pinned). A source with a
  `map` is someone else's zip: only mapped entries are unpacked and a
  `manifest.json` (name, size, sha256) is written for them; one without is a
  pack whose files are checked against its own manifest. The OCCT definition
  is `src/import/OcctComponent.{h,cpp}` (`mapOfficialEntry`: runtime DLLs from
  `win64/vc14/bin` and `3rdparty-*/*/bin[/win64]`, licence texts to
  `licenses/<lib>/`; `check` = `StepBackend::check`, so a folder that wouldn't
  load is deleted again; `useExisting` stores `occt/dir` only when Ready).
  miniz 3.0.2 is fetched as sources only and read/written through QFile
  callbacks, so Unicode paths work; every entry is checked for zip slip before
  anything is written. Speed and time left are left to the dialog (it has
  `progress(stage, done, total)` and a clock). Hashes of every file are
  checked at install only; `detect` only checks that the files exist.
- Phase 7 UI: `StepSupportDialog` (`src/ui/`, built on Linux too, where it only
  shows Built in / No plugin). Help › About shows the STEP state and names the
  menu item instead of a link (QMessageBox::about has no button for it).
  `StepSupportDialog::offerInstall` is the one place that asks; File › Import
  STEP, drops and `MotionStudio.exe part.step` all go through
  `importStepFile`, so all three carry on with the file after installing.
  Remove while the DLLs are loaded schedules the folder for the next start;
  installing again drops that. Checked in the app with `occt/downloadUrl` at a
  `file://` copy of the official zip: install ~2 s, 32 DLLs + 8 licence texts,
  import in the same run, Remove → removed at the next start.
- Phase 7 API: `scene.import` without OCCT fails with `step_unavailable`
  (tries `StepBackend::load()` first, so an install made meanwhile works). The
  libraries map unknown codes to their base error class with the code, so
  they needed no change. Components live in `StepBackend::componentsRoot()` =
  GenericDataLocation/MotionStudio/components (the same folder the app's
  AppLocalDataLocation gave, but also for `motionstudio-server`, whose
  application name differs). The server prints the STEP state at start;
  `--occt <dir>` looks only there (`StepBackend::setFirstDir`). Checked:
  empty folder → `step_unavailable`, `D:\occt\7.9.3` and the app-installed
  component → screw.step imports.
- Phase 8: `windows/MotionStudio.iss` (AppId A522E4B1-…, per user with an
  all-users option, AppUserModelID on the shortcuts = the one main.cpp sets,
  `.mstudio` ProgID + "Open with" for `.step/.stp`, the old version
  uninstalled first, user data kept unless the uninstaller is told otherwise,
  optional `/DOcctDir` task → `{app}\occt`). Stage = `cmake --install
  --component MotionStudio` + windeployqt + the MSVC CRT and OpenMP DLLs.
  `opengl32sw.dll` is left out on purpose (Mesa llvmpipe, GL 3.0; the
  viewport needs 3.3). windeployqt deploys the SVG icon engine and the TLS
  backend by itself; the script checks they are there. Result 0.1.0: 57
  files, 56 MB staged, 18 MB setup, 23 MB portable zip; `check-package.ps1`
  (install into a path with a space and an umlaut, Windows-only PATH, server,
  STEP import with and without `--occt`, the app's window, uninstall) passes.
  Not done yet: a clean Windows (Sandbox/VM) without Visual Studio.
- Phase 9 ffmpeg: `ffmpeg::component()` (`src/io/Ffmpeg.{h,cpp}`) pins
  FFmpeg-Builds' month-end LGPL build autobuild-2026-11-30-12-45, n8.1.3
  (`cmake/FfmpegRuntime.cmake`, 81,589,449 bytes, sha256 ee25bbe9…). It's
  the *shared* zip rather than a static ffmpeg.exe: 78 MB to download instead
  of 171 MB. Only `bin/ffmpeg.exe`, its seven DLLs (avcodec-62, avformat-62,
  avutil-60, avfilter-11, avdevice-62, swresample-6, swscale-9) and
  `LICENSE.txt` are kept, in `<components>/ffmpeg/8.1.3`. The install's check
  runs `ffmpeg -version`, so a folder that doesn't run isn't kept. FFmpeg-Builds
  deletes its daily builds within weeks but keeps month-end ones for about two
  years (its list went back to 2025-01), so move the pin forward before then.
  `ffmpeg/downloadUrl` overrides the URL. The build is `--enable-version3`
  (LGPL v3), and the app only runs it as a separate program the user
  downloads, so nothing of it ships in the installer.
- That build has no libx264 (GPL). It has libopenh264, h264_mf (Media
  Foundation), the GPU encoders and mpeg4. `ffmpeg::videoEncoder` reads
  `ffmpeg -encoders` at export time and takes libx264 (Linux system ffmpeg:
  same arguments as before, CRF 16), else libopenh264, else h264_mf, else
  mpeg4. The bitrate encoders get about 0.2 bits per pixel (12.4 Mbit/s at
  1080p30, at least 2 Mbit/s). The format item is now "MP4 video" because
  mpeg4 isn't H.264. GIF uses only built-in filters (palettegen/paletteuse).
- Export Video: `ffmpeg::executable()` looks in the components folder, then
  `PATH`. Without ffmpeg on Windows the dialog says MP4 and GIF need it and
  offers **Download ffmpeg (78 MB)**. That opens a progress dialog (stage,
  MB, Cancel); failures offer Retry. When it finishes, MP4 and GIF appear in
  the same dialog. Linux keeps the old "install ffmpeg" text. Tests:
  `ffmpegPicksTheBestH264Encoder`, `componentsMapTheFfmpegZip` (including a
  fake ffmpeg.exe failing the check).
- Checked in the app with UI Automation: with no ffmpeg, Export Video
  offers Download ffmpeg (78 MB). The install took 8 s and left ffmpeg.exe,
  7 DLLs, the licence and the manifest. MP4 and GIF then appear in the same
  dialog, MP4 selected. Exported at 720p30: an MP4 (H.264 Constrained
  Baseline via libopenh264, 4.9 Mbit/s on the moving solar system) and a GIF,
  both 142 frames over 4.73 s from robotic_arm, with frames that follow the
  run. Static scenes come out tiny (about 40 kbit/s): OpenH264 spends almost
  nothing on unchanged frames.
- Phase 9 API libraries: the Python and Kotlin live tests look for
  `motionstudio-server.exe` on Windows, and Python reads the server with
  `encoding="utf-8"`. That turned up a server bug: `print` used `qPrintable`
  (the ANSI code page), so the `·` in "Serving …" reached a pipe as 0xB7.
  It now writes UTF-8 (the console was already switched to UTF-8; Linux
  output is unchanged).
- The C++ library's Winsock branch built and connected the first time. Its
  `building` test failed on MSVC only: three range-for loops ran over
  `conn_->call(...).array()`, a reference into a temporary reply that is
  destroyed before the loop runs (GCC happened to keep the memory). They now
  hold the reply first. `OBJ()` became variadic (MSVC warned C4003 about the
  empty argument).
- Results against `build\motionstudio-server.exe`: Python 23 tests (3 skipped:
  no NumPy here), C++ 76 checks in the four runs, Kotlin 12 tests. Kotlin's
  `jvmToolchain(17)` needs a JDK 17; Temurin 17.0.21.1 is unpacked at
  `D:\jdk-17` (zip, SHA-256 checked, nothing installed system-wide) and the
  runner sets `JAVA_HOME` to it. `scripts\win\test\api-tests.ps1 [-Only
  python,cpp,kotlin]` runs the suites; the README spells out the commands.
- The API dialog's Python quick start says `py -m pip install
  motionstudio-api` and `py example.py` on Windows, `pip` and `python3
  example.py` elsewhere. The Kotlin quick start is only the Gradle dependency,
  so it has nothing to change.
- §12 run on the laptop (dev build from `run.bat`, 2026-12-03), driven with
  UI Automation and screenshots. Passed: all ten templates load and run at
  1.00× (simulated time over 5 s of wall time), the physics ones with MuJoCo
  (parts ride the belts and land in the bins); STEP with nothing installed:
  File › Import STEP asks, installs the official zip (247 MB at ~31 MB/s),
  then asks the up axis and imports without a restart (OpenArm right arm,
  51 MB, 306 objects, ~40 s); Ready shows version and folder; a deleted
  `TKXSBase.dll` gives Broken naming it, and Repair fixes it; Remove while
  loaded is deferred to the next start, then importing asks again; a wrong
  folder for "Use an existing installation" is refused naming `TKernel.dll`,
  `D:\occt\7.9.3` is accepted; `motionstudio-server` answers
  `step_unavailable` without OCCT and imports with it; joints built through
  the motors' cylinder axes (API `object.features`) move the arm and refuse
  an out-of-range target; rigid-body boxes land on a rigid-body table; save
  to and reopen from `Prüfung Ωmega ü\OpenArm Zelle.mstudio`; Robot API
  connects in 30–60 ms; OPC UA client connects in under a second, writes
  Start, Play/Pause/Reset work, closing the app while connected exits with
  code 0; Modbus listens on 502 without admin rights and answers a read; MP4
  and GIF export (720p, valid H.264); the title bar follows the light theme.
- Fixed on the way: SolidWorks names every instance `NAUO<n>`, so imports
  showed those instead of the part names (now the part's name); the OPC UA
  server polled every 5 ms with no client (3–7 % of a core while idle; now
  50 ms without a client, 0.2 %); Check Files found a damaged install but
  offered no Repair in the Ready state; a repair while OCCT is loaded left
  `7.9.3.old` behind (now removed at the next start); the Robot API quick
  start moved 50 mm up first, out of reach for the robotic arm template's
  stretched-up home pose (now down first, then back up).
- Collision is opt-in: a part without a rigid body (or belt) doesn't collide,
  so a table needs a rigid body (as the templates' bins have) for parts to
  rest on it.
- Not checked here, for the owner: the installer (Start menu, icon, `.mstudio`
  association, double-click in Explorer, uninstall), display scaling at
  125–200 %, dragging a `.step` onto the window, a real network drop
  mid-download (here a download killed halfway was installed afterwards with
  its hash verified, but at this speed a resume can't be told from a fresh
  download), and the discrete GPU (this laptop has only Intel UHD; the
  Optimus/AMD exports are in `main.cpp`).