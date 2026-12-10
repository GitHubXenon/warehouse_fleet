# Warehouse Fleet Management System

A C++17-based warehouse fleet management framework with a local browser-based operations console. The system manages multiple AMRs on a 2D warehouse grid, covering task assignment, parallel path planning, traffic arbitration, runtime state tracking, and scheduling logs.

The visualization interface is driven by live snapshots produced by the C++ scheduler rather than by a standalone animation. Robot position, task state, battery level, waiting cycles, and planned routes are all reflected from the running scheduler; pause, resume, step, and speed control act directly on the scheduling thread.

## Demo

![Demo](docs/demo/warehouse.gif)

This is just one small example. The framework is intended to be reused and extended for similar warehouse tasks such as path planning, obstacle avoidance, traffic coordination, and grid-based dispatch control.

![Demo](docs/demo/web.png)

This framework features background monitoring and scheduling capabilities, allowing for real-time monitoring of both the robots and the warehouse status.

## 1. Feature Scope

- Fleet management: tracks robot position, battery level, task phase, operating state, and cumulative travel distance.
- Task management: tracks queued, assigned, active, and completed transport tasks.
- Task allocation: computes assignment cost from the robot’s distance to the pickup point, transport distance, battery level, and task priority.
- Path planning: supports A* and Dijkstra through the `IPathPlanner` interface; planning takes other robots’ current occupied cells into account.
- Multi-robot traffic management: handles target-cell contention, head-on swaps, and blocked target conflicts, and supports conflict-free convoy motion.
- Parallel computing: uses a fixed-size C++ thread pool to plan paths for multiple robots in parallel.
- Async logging: uses a thread-safe queue plus a dedicated log consumer thread; runtime records are written to `logs/fleet.log`.
- Real-time visualization: the local web console shows the warehouse floor plan, shelves, robots, planned routes, pickup points, delivery points, battery level, and task queues.
- Runtime control: supports pause, resume, single-cycle stepping, 0.5× / 1× / 2× / 4× speed adjustment, and session termination.
- Automated testing: CTest covers algorithms, traffic conflicts, concurrency infrastructure, and the full scheduling runtime.

## 2. Software Architecture

```text
Warehouse Fleet System
        |
   FleetScheduler
        |
+-------+-------------------+-------------------+
|                           |                   |
TaskAllocator        Parallel Planner     Arrival Handler
|                      (ThreadPool)              |
TaskManager           +-- A* Robot 1        RobotManager
                      +-- A* Robot 2             |
                      +-- A* Robot N             |
                              |                  |
                              +--------+---------+
                                       |
                                 TrafficManager
                                       |
                             Atomic fleet state update
                                       |
                   +-------------------+-------------------+
                   |                                       |
            FleetSnapshot                             AsyncLogger
                   |                                       |
             DashboardServer                        logs/fleet.log
                   |
          Browser Operations UI
        (warehouse / robots / tasks)
```

### Thread Model

| Execution thread | Responsibility | Synchronization |
|---|---|---|
| Scheduler thread | Periodic task allocation, path collection, traffic arbitration, and state progression | Internal mutex protection in managers; condition variables |
| Planner workers | Parallel path search for multiple robots | `std::packaged_task`, `std::future`, thread-pool task queue |
| Logger consumer | Consumes logs and writes to the terminal and file | Thread-safe queue, `std::mutex`, `std::condition_variable` |
| Dashboard server | Provides the local page, telemetry JSON, and runtime control endpoints | Dedicated socket service thread; scheduler reads through thread-safe snapshots |
| Main thread | Initializes modules, starts services, handles shutdown and cleanup | `std::thread::join` |

Planning threads only compute paths; they do not directly move robots. After each scheduling cycle, the results are collected, arbitration is performed by `TrafficManager`, and `RobotManager::apply_tick()` updates positions in batch. The browser only reads `FleetSnapshot` and never touches the internal robot containers directly.

## 3. Project Layout

```text
warehouse_fleet/
├── CMakeLists.txt
├── README.md
├── VERSION
├── LICENSE
├── app/
│   └── main.cpp
├── config/
│   └── fleet.conf
├── docs/
│   └── demo/
│       └── warehouse.gif
├── include/fleet/
│   ├── common/           # concurrency queue, thread pool, async logger, base types
│   ├── core/             # warehouse grid map
│   ├── planning/         # A*, Dijkstra, planner factory
│   ├── robot/            # robot state management and behavior control
│   ├── runtime/          # scheduler, telemetry snapshot, web service interface
│   ├── task/             # task management and task allocation
│   ├── traffic/          # multi-robot traffic arbitration
│   └── visualization/    # terminal rendering
├── maps/
│   └── warehouse.map
├── scripts/
│   ├── build.sh
│   └── run.sh
├── src/                  # C++ module implementations
├── tests/                # automated tests
└── ui/
    └── index.html        # local visualization console
```

## 4. Linux Build and Run

Dependencies:

- Linux x86_64 or ARM64
- CMake 3.16 or newer
- GCC 9+ or Clang 10+ with C++17 support
- POSIX Threads
- A browser with modern JavaScript support for the visualization interface

No ROS 2, Gazebo, Qt, OpenCV, Node.js, or Python is required. The web UI is served by the local C++ HTTP service, so no frontend dependency installation is needed.

Install build tools on Ubuntu / Debian:

```bash
sudo apt update
sudo apt install -y build-essential cmake
```

Run from the repository root:

```bash
chmod +x scripts/build.sh scripts/run.sh
./scripts/build.sh
```

The build script configures CMake, builds the main program and the test binary, and runs CTest. In a normal run, you should see `100% tests passed`.

Start the visualization system:

```bash
./scripts/run.sh
```

The program starts the C++ scheduler and local web service, and tries to open the default browser when a desktop session is available. The console also prints the access address, which defaults to:

```text
http://127.0.0.1:8765
```

Keep the terminal open while the program is running. To end the session normally, click **End session** in the UI or return to the terminal and press `Ctrl+C`.

If the default port is already in use, you can choose another one:

```bash
./scripts/run.sh config/fleet.conf 8766
```

A Linux server without a graphical desktop can still run the service, and you can access it from a browser on another machine through the forwarded port. The service binds only to `127.0.0.1` by default, so it does not listen on external network interfaces.

### Headless Mode

To run only the scheduler and wait for completion, which is useful for automated tests or command-line server environments:

```bash
./build/warehouse_fleet config/fleet.conf --headless
```

## 5. Visualization Console

The console is provided by the same C++ process, and the page reads real-time telemetry from `/api/snapshot`.

| Area | What it shows |
|---|---|
| Facility map | Warehouse floor plan, shelves, robot positions, actual planned routes, and task endpoints |
| Fleet metrics | Online robots, active robots, completed tasks, pending tasks, and cumulative grid travel |
| Robot telemetry | Selected robot coordinates, target, battery, task phase, payload, and waiting cycle |
| Transport orders | Task ID, priority, pickup point, delivery point, assigned robot, and task status |
| Fleet units | Current state and task assignment of all robots |
| Operations feed | Local event stream derived from scheduler state changes |
| Simulation controls | Pause, resume, single-step, speed adjustment, and session termination |

Clicking a robot on the map or a `Fleet units` card below it shows detailed telemetry for that robot. Turning off routes or task markers can reduce map overlays.

### Control Endpoints

The service is intended for the local console only:

- `GET /api/snapshot`: fetches fleet state, map, tasks, and route snapshots.
- `GET /health`: checks service health.
- `POST /api/control`: controls the scheduler, supporting `pause`, `resume`, `step`, and `speed`.
- `POST /api/exit`: ends the current session.

## 6. Runtime Parameters

Runtime parameters are stored in `config/fleet.conf`:

```text
control_period_ms=100
planner_threads=4
planner_type=astar
max_cycles=1800
render_interval=10
movement_battery_cost=0.15
map_file=maps/warehouse.map
log_file=logs/fleet.log

# robot=id,x,y,battery_percent
robot=1,2,2,100
robot=2,18,3,100
robot=3,9,10,100
robot=4,18,9,100

# task=id,pickup_x,pickup_y,dropoff_x,dropoff_y,priority
task=1001,6,3,19,1,3
task=1002,13,6,18,6,4
task=1003,4,9,10,11,2
task=1004,15,9,2,5,1
```

`planner_threads` is the size of the path-planning thread pool, and it does not need to match the robot count. `control_period_ms` is the waiting time at the end of each control cycle; the actual cycle also includes planning, arbitration, and state-update time.

The map uses an equal-width text grid: `#` marks blocked shelves or boundaries, and `.` marks passable floor. The origin is at the top-left corner, with X increasing to the right and Y increasing downward. Robot start positions, pickup points, and delivery points must all be on passable cells.

After changing the configuration or map, no recompilation is needed; just restart the program. If you change C++ source code, run `./scripts/build.sh` again.

## 7. Debugging and Memory Checks

Enable AddressSanitizer and UndefinedBehaviorSanitizer:

```bash
cmake -S . -B build-asan \
  -DCMAKE_BUILD_TYPE=Debug \
  -DENABLE_SANITIZERS=ON \
  -DBUILD_TESTING=ON
cmake --build build-asan --parallel
ctest --test-dir build-asan --output-on-failure
```

Enable ThreadSanitizer separately to check for data races; it cannot be used together with AddressSanitizer:

```bash
cmake -S . -B build-tsan \
  -DCMAKE_BUILD_TYPE=Debug \
  -DENABLE_THREAD_SANITIZER=ON \
  -DBUILD_TESTING=ON
cmake --build build-tsan --parallel
ctest --test-dir build-tsan --output-on-failure
```

View runtime logs with:

```bash
tail -f logs/fleet.log
```

## 8. Current Version Notes

The current release is a runnable discrete-time fleet scheduling framework with a 2D warehouse operations UI. The robot graphics, shelf appearance, and floor markings in the interface are used to represent the grid map and scheduling state; the same core is organized so it can be reused for different warehouse layouts and operating rules.

The current traffic strategy provides basic discrete-time conflict constraints and serves as a foundation for AGV workflows. With additional modules, the framework can be connected to ROS 2 communication, SLAM, LiDAR obstacle avoidance, time-expanded path reservation, deadlock recovery in narrow corridors, charging scheduling, fault takeover, and network communication fault tolerance.

### Dense warehouse replay layout (v1.1.2)

The Gazebo replay scene uses four straight, horizontal rack rows. Every rack is aligned to the world axes, while row offsets and spacing vary intentionally so the floor plan is structured without being mirror-symmetric. The narrow aisles are represented in `maps/warehouse.map` as blocked rack footprints expanded by the AMR clearance radius.

Task pickup cells are aisle-side approach points. The cargo itself is assigned to an explicit shelf and level in `config/cargo_layout.conf`. During replay, the cargo starts on that shelf, moves onto the assigned AMR when the trace reports `carrying=1`, and appears at the delivery cell after drop-off. Additional visual cartons populate the remaining shelf levels.

The replay bridge performs a swept-segment collision check between consecutive interpolated poses. It checks the full movement segment against each oriented rack footprint rather than only the destination pose, which guards against fast trace updates skipping through a rack.

Run the full workflow from the project root:

```bash
./scripts/build.sh
./scripts/run_gazebo.sh
```

`run_gazebo.sh` clears the previous trace, runs the scheduler in headless mode to create a fresh trace, then opens `sim/worlds/warehouse_replay.world`. The replay is slowed to one quarter speed and each recorded movement interval is subdivided into ten visual interpolation steps.

The core scheduler and runtime tests are run by `scripts/build.sh`. The Gazebo replay plugin is compiled on systems where Gazebo 11 development headers and libraries are installed.

### Replay scene reliability update (v1.1.3)

The replay plugin waits until all 16 rack models are visible to Gazebo before inserting shelf stock, task cartons, and route markers or moving any robot. This avoids a plugin startup race in which the collision cache could be empty and the task cargo could be created before its rack was available. The robot clearance radius is set to cover the larger chassis variants, and each replay movement is checked along the full segment as well as at its starting pose.

Task-specific cartons are visible on the aisle-facing shelf edge. When the trace changes the task's `carrying` flag to `1`, the corresponding carton is moved onto that robot's top deck; when carrying ends, it remains at the configured drop-off location. The replay log prints pickup and delivery transitions. On successful scene initialization it should report `16 racks` and `4 task cartons`; later, pickup and delivery events appear as `[cargo]` log lines.

`scripts/run_gazebo.sh` performs an incremental build on every start so an older plugin library is not silently reused.

## License

MIT License
