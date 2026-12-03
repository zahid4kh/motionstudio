# MotionStudio robot API

Control MotionStudio's robots and stations from code in **Python**, **C++** or **Kotlin**. Your program can:

- move a robot's tool in straight lines and make joint moves;
- go to the poses you taught;
- walk a humanoid: ahead, sideways, turning, to a spot or along a path;
- run several machines at once;
- read and write the automation's signals;
- build the scene itself: import CAD, group it, add joints through its geometry, belts, physics, sensors, poses, sequences and part flow, and save the project (a digital twin from a script).

Every library speaks the same small protocol ([PROTOCOL.md](PROTOCOL.md)) and needs nothing else.

```python
import motionstudio as ms

with ms.connect() as studio:
    robot = studio.robot("Robot")
    robot.move_l(z=100)                 # straight line; only z changes
    robot.move_by(y=-50, speed=100)     # 50 mm down at 100 mm/s
    robot.move_joints(A1=30)            # a joint move
    studio.signals["Start"] = True

    walker = studio.humanoid()          # a humanoid on legs
    walker.walk(1000)                   # a metre ahead
    walker.turn(90)                     # a quarter turn to its left
    walker.walk_path([(1000, 0), (1000, 1000), (0, 1000)])   # x, z in mm

    scene = studio.scene                # building
    station = scene.import_file("station.step")
    table = scene.add_frame("Table", parent=station)
    scene.add_joint("Turn", station, table, (0, 1, 0), min=-90, max=90)
    scene.save("station.mstudio")
```

| | Folder | Get it |
|---|---|---|
| Python 3.8+ | [python/](python/) | `pip install motionstudio-api` (PyPI) |
| C++17 | [cpp/](cpp/) | the source archive `motionstudio-cpp-0.3.0.tar.gz` on the [v0.3.0 release](https://github.com/zahid4kh/motionstudio/releases/tag/v0.3.0): FetchContent, or install + `find_package(motionstudio 0.3)`, or pkg-config ([cpp/README.md](cpp/README.md#getting-it)) |
| Kotlin / JVM 17+ | [kotlin/](kotlin/) | `implementation("io.github.zahid4kh:motionstudio:0.3.0")` (Maven Central) |

### Making the releases

| | Command | Gives | Publish it |
|---|---|---|---|
| Python | `python/package.sh` | `python/dist/*.whl`, `*.tar.gz` | `python/.build-venv/bin/twine upload python/dist/*` (a PyPI API token) |
| C++ | `cpp/package.sh` | `cpp/dist/motionstudio-cpp-<v>.tar.gz`, `.zip`, `.sha256` | attach them to a GitHub release (or any public URL) |
| Kotlin | `cd kotlin && ./gradlew centralBundle` | `kotlin/build/distributions/motionstudio-<v>-bundle.zip` (signed) | central.sonatype.com › Publish Component |

The version is in `python/pyproject.toml`, `cpp/CMakeLists.txt` and `kotlin/build.gradle.kts`; change all three together.

## What to connect to

- **The app.** **Tools › Robot API** runs the server. It is on by default, on port 5800, for this computer only. The window lists the robots in the open scene and shows a quick start for it.
- **`motionstudio-server`.** This serves a project without the app window, for automated tests, CI, or a machine without a display. Without a project it serves an empty scene to build in. It is built next to the app (`build/motionstudio-server`).

```sh
motionstudio-server cell.mstudio            # a project
motionstudio-server --robot "6-axis 0.9"     # a robot from a Robot Builder preset
motionstudio-server --humanoid "Full-size"   # a humanoid from a Humanoid Builder preset
motionstudio-server --presets                # list them
motionstudio-server --speed 10 --port 5801 --any   # 10× real time, another port, every network interface
```

## The model

- **Robots.** A robot is the set of actuated joints below one object: an arm, a humanoid, a gantry, a turntable. Address it by its name (or its path, `"Cell/Robot"`).
- **Tools.** A robot's tool is its frame named TCP. A humanoid has two, `Left Hand TCP` and `Right Hand TCP`.
- **Units.** Millimetres, degrees and seconds. **Y is up**, as in MotionStudio.
- **Poses.** A pose is `x y z rx ry rz`, with the rotation as Euler XYZ in degrees.
- **Frames.** Cartesian targets are in the robot's base frame unless you pass `frame="world"`, `"tool"` or an object's name.
- **Moves.** `move_l` goes in a straight line, `move_j` makes a joint move to a pose, `move_by` moves relative to where the tool is, and `move_joints` sets joint values. For absolute targets, the coordinates you leave out stay as they are.
- **Waiting.** Every move waits until it is done. With `wait=False` you get a `Motion` back to wait for later. Motions that share joints run in order; the others run together.
- **Errors.** A target out of reach or a joint out of its range fails before anything moves, with a message that says why.
- **Walking.** A robot with a `Left Foot` and a `Right Foot` (a humanoid built on legs) walks: `walk(forward, sideways, turn)`, `turn`, `walk_to(x, z)` and `walk_path(points)`. Its whole body is carried along while each foot steps onto the floor and stays put until it lifts. Points are `x, z` on the floor, in the world, the robot's own frame or an object's. Step length, height, speed and arm swing are optional; the rest comes from the legs. `stop_walking()` finishes the step and brings the feet together.
- **Simulation.** The simulation starts by itself when a program moves something. Waits and timeouts count simulation seconds.

## Examples

Each library has the same examples:

- `square`: a 200 mm square in straight lines;
- `two_motions`: motions without waiting, queueing and stopping;
- `humanoid_wave`: joint moves and a hand moved as a tool;
- `walk_square`: a humanoid walks a square, side by side and then as one path;
- `walk_patrol`: a humanoid patrols waypoints without waiting, while the program watches it, then stops gracefully.

## Tests

Each library has a live test that starts `motionstudio-server` and drives it:

```sh
cd python && python3 -m unittest discover -s tests
cd cpp && ./tests/run.sh
cd kotlin && ./gradlew test
```

Set `MOTIONSTUDIO_SERVER` if the server isn't at `../build/motionstudio-server`.

On Windows the tests look for `build\motionstudio-server.exe`; Qt's and MuJoCo's `bin` folders must be on `PATH` for the server to start. Python is `py -m unittest discover -s tests`, Kotlin `gradlew.bat test` (with a JDK 17 in `JAVA_HOME` or found by Gradle). `tests/run.sh` is a shell script; the C++ test runs the same way by hand from a Visual Studio developer prompt:

```bat
cd cpp
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build
start /b ..\..\build\motionstudio-server.exe --robot "6-axis 0.9" --port 58123 --speed 20
build\live_test.exe 58123
```

and with `actuators` (server: `..\..\templates\indexing_table.mstudio`), `walking` (`--humanoid "Full-size"`) and `building` (no project) as the second argument.
