# Warehouse Fleet Management System

基于 C++17 的仓储移动机器人车队管理与路线调度系统，提供本机浏览器可视化运维控制台。系统在二维仓库地图中管理多台 AMR，完成任务分配、并行路径规划、交通冲突仲裁、运行状态跟踪和调度日志记录。

可视化界面不是独立播放的动画：机器人位置、任务状态、电量、等待周期和规划路线均来自 C++ 调度器的实时快照；暂停、继续、单步和速度调整也会直接作用于调度线程。

## 1. 功能范围

- **车队管理**：维护机器人位置、电量、任务阶段、运行状态和累计行驶距离。
- **任务管理**：维护待执行、已分配、执行中和已完成的运输任务。
- **任务分配**：根据机器人到取货点的距离、运输距离、电量和任务优先级计算分配代价。
- **路径规划**：支持 A* 与 Dijkstra，通过 `IPathPlanner` 接口调用；路径搜索考虑其他机器人当前占用的格子。
- **多机器人交通管理**：处理目标格争用、对向交换和被占用目标格冲突，支持无冲突的队列跟进移动。
- **并行计算**：固定大小的 C++ 线程池并行执行多个机器人路径规划任务。
- **异步日志**：线程安全队列与独立日志消费线程，运行记录写入 `logs/fleet.log`。
- **实时可视化**：本机 Web 控制台显示仓库平面图、货架、机器人、规划路线、取货点、交付点、电量和任务队列。
- **运行控制**：支持暂停、继续、单周期步进、0.5×/1×/2×/4×速度调整和结束会话。
- **自动化测试**：CTest 集成算法、交通冲突、并发基础设施和完整调度运行测试。

## 2. 软件架构

```text
                       Warehouse Fleet System
                                  |
                         FleetScheduler
                                  |
              +-------------------+-------------------+
              |                   |                   |
        TaskAllocator       Parallel Planner      Arrival Handler
              |             (ThreadPool)                |
         TaskManager          +-- A* Robot 1        RobotManager
                              +-- A* Robot 2             |
                              +-- A* Robot N             |
                                      |                   |
                                      +---------+---------+
                                                |
                                         TrafficManager
                                                |
                                     Atomic fleet state update
                                                |
                         +----------------------+--------------------+
                         |                                           |
                  FleetSnapshot                               AsyncLogger
                         |                                           |
                  DashboardServer                           logs/fleet.log
                         |
                Browser Operations UI
              (warehouse / robots / tasks)
```

### 线程模型

| 执行线程 | 职责 | 同步方式 |
|---|---|---|
| Scheduler thread | 周期性任务分配、收集路径结果、交通仲裁和状态推进 | 管理器内部互斥保护；控制条件变量 |
| Planner workers | 并行执行多个机器人的路径搜索 | `std::packaged_task`、`std::future`、线程池任务队列 |
| Logger consumer | 消费日志并写入终端和文件 | 线程安全队列、`std::mutex`、`std::condition_variable` |
| Dashboard server | 提供本机页面、遥测 JSON 和运行控制接口 | 独立 socket 服务线程；调度器通过线程安全快照接口访问 |
| Main thread | 初始化模块、启动服务、处理退出和资源回收 | `std::thread::join` |

规划线程只计算路径，不直接修改机器人位置。每个调度周期收集规划结果后，由 `TrafficManager` 仲裁，再由 `RobotManager::apply_tick()` 批量更新位置。浏览器只读取 `FleetSnapshot`，不会直接访问或修改机器人管理器内部容器。

## 3. 工程目录

```text
warehouse_fleet/
├── CMakeLists.txt
├── README.md
├── VERSION
├── app/
│   └── main.cpp
├── config/
│   └── fleet.conf
├── include/fleet/
│   ├── common/           # 并发队列、线程池、异步日志、基础类型
│   ├── core/             # 仓库栅格地图
│   ├── planning/         # A*、Dijkstra 与规划器工厂
│   ├── robot/            # 机器人状态管理与行为控制
│   ├── runtime/          # 调度器、遥测快照与 Web 服务接口
│   ├── task/             # 任务管理与任务分配
│   ├── traffic/          # 多机器人交通仲裁
│   └── visualization/    # 终端渲染
├── maps/
│   └── warehouse.map
├── scripts/
│   ├── build.sh
│   └── run.sh
├── src/                  # C++ 模块实现
├── tests/                # 自动化测试
└── ui/
    └── index.html        # 本机可视化控制台
```

## 4. Linux 构建与运行

依赖：

- Linux x86_64 或 ARM64
- CMake 3.16 或更高版本
- 支持 C++17 的 GCC 9+ 或 Clang 10+
- POSIX Threads
- 支持现代 JavaScript 的浏览器（用于可视化界面）

无需安装 ROS 2、Gazebo、Qt、OpenCV、Node.js 或 Python。Web 界面由本地 C++ HTTP 服务提供，不需要下载前端依赖。

Ubuntu / Debian 环境安装构建工具：

```bash
sudo apt update
sudo apt install -y build-essential cmake
```

在工程根目录执行：

```bash
chmod +x scripts/build.sh scripts/run.sh
./scripts/build.sh
```

编译脚本会配置 CMake、构建主程序和测试程序，并运行 CTest。正常情况下应看到 `100% tests passed`。

启动可视化系统：

```bash
./scripts/run.sh
```

程序会启动 C++ 调度器和本机 Web 服务，并在存在桌面会话时尝试打开默认浏览器。控制台也会打印访问地址，默认是：

```text
http://127.0.0.1:8765
```

请保持启动程序的终端开启。正常结束时，可以在界面中点击 **End session**，也可以回到终端按 `Ctrl+C`。

如果默认端口已经被占用，可以指定其他端口：

```bash
./scripts/run.sh config/fleet.conf 8766
```

无图形桌面的 Linux 服务器也可以运行服务，然后从有浏览器的本机环境访问服务器上相应的转发端口。服务默认只绑定 `127.0.0.1`，不会直接监听外部网卡。

### 无浏览器模式

仅运行调度器并等待其完成（用于自动化测试或服务器命令行环境）：

```bash
./build/warehouse_fleet config/fleet.conf --headless
```

## 5. 可视化控制台

控制台由同一个 C++ 进程提供，页面通过 `/api/snapshot` 获取实时遥测数据。

| 区域 | 显示内容 |
|---|---|
| Facility map | 仓库平面图、货架、机器人位置、实际规划路径和任务端点 |
| Fleet metrics | 在线机器人、活动机器人、已完成任务、未完成任务和累计行驶格数 |
| Robot telemetry | 选中机器人的坐标、目标、电量、任务阶段、载荷和等待周期 |
| Transport orders | 任务编号、优先级、取货点、交付点、分配机器人和任务状态 |
| Fleet units | 所有机器人当前状态和任务分配 |
| Operations feed | 从调度器状态变化中整理出的本地事件流 |
| Simulation controls | 暂停、继续、单周期步进、速度调整和结束会话 |

点击地图中的机器人或下方 Fleet units 卡片，可以查看对应机器人的详细遥测信息。关闭 Routes 或 Task markers 可以减少地图叠加信息。

### 控制接口

服务仅供本机控制台使用：

- `GET /api/snapshot`：获取车队状态、地图、任务和路径快照。
- `GET /health`：检查服务状态。
- `POST /api/control`：控制调度器，支持 `pause`、`resume`、`step` 和 `speed`。
- `POST /api/exit`：结束当前会话。

## 6. 修改运行参数

运行参数位于 `config/fleet.conf`：

```ini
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

`planner_threads` 是路径规划线程池大小，不要求与机器人数量相同。`control_period_ms` 是控制周期末尾的等待时长，实际周期还包括规划、冲突仲裁和状态更新耗时。

地图采用等宽字符栅格：`#` 表示不可通行的货架或边界，`.` 表示可通行地面。坐标原点位于左上角，X 向右增加，Y 向下增加。机器人起点、取货点和交付点必须位于可通行格。

修改配置或地图后无需重新编译，重新启动即可生效。修改 C++ 源代码后需要重新执行 `./scripts/build.sh`。

## 7. 调试与内存检查

启用 AddressSanitizer 和 UndefinedBehaviorSanitizer：

```bash
cmake -S . -B build-asan \
  -DCMAKE_BUILD_TYPE=Debug \
  -DENABLE_SANITIZERS=ON \
  -DBUILD_TESTING=ON
cmake --build build-asan --parallel
ctest --test-dir build-asan --output-on-failure
```

单独启用 ThreadSanitizer 检查数据竞争（不能与 AddressSanitizer 同时启用）：

```bash
cmake -S . -B build-tsan \
  -DCMAKE_BUILD_TYPE=Debug \
  -DENABLE_THREAD_SANITIZER=ON \
  -DBUILD_TESTING=ON
cmake --build build-tsan --parallel
ctest --test-dir build-tsan --output-on-failure
```

查看运行日志：

```bash
tail -f logs/fleet.log
```

## 8. 当前版本边界

当前项目是一套可运行的离散时间车队调度软件和 2D 仓库运维可视化界面。界面中的机器人图形、货架外观和地面标识用于表达栅格地图与调度状态；它不是经过物理标定的 3D 仿真，也不代表真实机器人外形、动力学或传感器数据。

当前交通策略提供基本的离散时间冲突约束，但不是完整工业级 MAPF。尚未实现真实 AMR 驱动、ROS 2 通信、SLAM、激光雷达避障、时间扩展路径预留、复杂窄通道死锁恢复、充电调度、故障接管和网络通信容错。

后续可以在不推翻调度核心的前提下继续接入 ROS 2、真实机器人适配层、3D 仿真平台，以及更完整的多智能体路径规划算法。

## Dense warehouse replay layout (v1.1.2)

The Gazebo replay scene now uses four straight, horizontal rack rows. Every rack is aligned to the world axes (90-degree model rotation); row offsets and spacing vary intentionally, so the floor plan is structured without being mirror-symmetric. The narrow aisles are represented in `maps/warehouse.map` as blocked rack footprints expanded by the AMR clearance radius.

Task pickup cells are aisle-side approach points. The cargo itself is assigned to an explicit shelf and level in `config/cargo_layout.conf`. During replay, the cargo starts on that shelf, moves onto the assigned AMR when the trace reports `carrying=1`, and appears at the delivery cell after drop-off. Additional visual cartons populate the remaining shelf levels.

The replay bridge performs a swept-segment collision check between consecutive interpolated poses. It checks the whole movement segment against each oriented rack footprint, rather than checking only the destination pose. This guards against fast trace updates skipping through a rack.

Run the full workflow from the project root:

```bash
./scripts/build.sh
./scripts/run_gazebo.sh
```

`run_gazebo.sh` clears the previous trace, runs the scheduler in headless mode to create a fresh trace, then opens `sim/worlds/warehouse_replay.world`. The replay is slowed to one quarter speed and each recorded movement interval is subdivided into ten visual interpolation steps.

The core scheduler and runtime tests are run by `scripts/build.sh`. The Gazebo replay plugin is compiled on systems where Gazebo 11 development headers and libraries are installed.

## Replay scene reliability update (v1.1.3)

The replay plugin now waits until all 16 rack models are visible to Gazebo before inserting shelf stock, task cartons and route markers or moving any robot. This avoids a plugin startup race in which the collision cache could be empty and the task cargo could be created before its rack was available. The robot clearance radius is set to cover the larger chassis variants, and each replay movement is checked along the full segment as well as at its starting pose.

Task-specific cartons are visible on the aisle-facing shelf edge. When the trace changes the task's `carrying` flag to `1`, the corresponding carton is moved onto that robot's top deck; when carrying ends, it remains at the configured drop-off location. The replay log prints pickup and delivery transitions. On successful scene initialization it should report `16 racks` and `4 task cartons`; later, pickup and delivery events appear as `[cargo]` log lines. `scripts/run_gazebo.sh` performs an incremental build on every start so an older plugin library is not silently reused.
