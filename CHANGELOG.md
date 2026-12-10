# Changelog

## 1.1.5 — fix Gazebo launcher trace path

- Defined `TRACE_FILE` as the project-local `logs/gazebo_trace.txt` before using it, fixing the `set -u` unbound-variable failure that stopped Gazebo from launching.
- Added explicit checks for the world file, backend executable, replay plugin, and generated non-empty trace.
- On backend failure, print the complete backend log instead of silently stopping before Gazebo starts.
- Resolve all paths from the project root, so `./scripts/run_gazebo.sh` works regardless of the caller's current directory.

## 1.1.4 — align GoogleTest traffic cases with the dense warehouse map

- Fixed the GoogleTest traffic-manager cases to use the unobstructed aisle row (`y=3`) instead of the old row (`y=1`), where cell `(3,1)` is occupied by a rack in the denser map.
- Added explicit walkability assertions for all convoy test cells so future map/layout changes fail with a clear test precondition rather than a misleading convoy-arbitration failure.
- Kept the traffic arbitration algorithm unchanged; the convoy logic was already correct and the fallback test suite already exercised it using the free aisle row.

## 1.1.3 — replay scene reliability and cargo pickup display

- Delayed shelf, stock, task-cargo and route-marker insertion until all 16 rack models are discoverable. Robot replay is held until rack collision geometry is available, avoiding startup races that could disable collision checks and omit shelf cargo.
- Increased the replay collision footprint to cover the largest AMR chassis variant and added a start-pose validity check plus swept-segment checks.
- Cargo cartons are explicitly placed on the aisle-facing edge of named rack shelves, move to the assigned robot roof when the trace reports `carrying=1`, and remain at the delivery point after drop-off. Pick/delivery transitions are logged.
- Replay time is measured from scene initialization and resets cleanly when Gazebo simulation time is reset.
- `run_gazebo.sh` now always performs an incremental build, preventing an old existing plugin `.so` from being loaded after source changes.

## 1.1.2 - Structured warehouse and collision-safe replay

- Replaced the scattered, slightly rotated rack placement with four axis-aligned horizontal rows. Row offsets, row spacing, and left/right bank positions are staggered to avoid a mirrored layout.
- Rebuilt `maps/warehouse.map` to match the physical rack footprints with robot-clearance inflation.
- Moved transport pickup waypoints to aisle-side approach cells; task endpoints and robot parking cells are walkable in the revised map.
- Added `config/cargo_layout.conf` to bind each transport's cargo to a specific rack, shelf level, and rack-local slot.
- Added visual stock cartons on all rack levels. Task cartons start on their configured shelves, move onto the AMR roof while carried, and move to the drop-off cell after delivery.
- Replaced destination-only collision testing with a swept-segment collision check against oriented rack footprints.
- Updated traffic-manager unit-test coordinates to use the new free aisle row.
- Verified the core test suite and a complete four-task headless run; all four tasks finish, and the recorded path samples do not intersect the inflated rack footprints.

## 1.1.1 - Runtime configuration fix

- Moved task 1001 pickup and task 1004 pickup/dropoff cells onto walkable aisle cells.
- Improved startup validation errors to report the exact invalid pickup/dropoff coordinate.

## 1.1.0

- Added a browser-based warehouse operations console served by the C++ application on loopback.
- Added cycle-consistent `FleetSnapshot` telemetry for robot states, task states, maps, and computed paths.
- Added live facility rendering with storage rack visuals, AMR unit models, route overlays, task endpoints, and battery indicators.
- Added robot selection, transport-order monitoring, fleet metrics, pause/resume, single-cycle stepping, speed adjustment, and session termination controls.
- Added a headless scheduler mode so CTest can exercise the runtime without keeping the dashboard server open.
- Kept the original planning, task allocation, traffic arbitration, logging, and test modules as the scheduling core.

## 1.1.3 — replay scene reliability and cargo pickup display

- Delayed shelf, stock, task-cargo and route-marker insertion until all 16 rack models are discoverable. Robot replay is held until rack collision geometry is available, avoiding startup races that could disable collision checks and omit shelf cargo.
- Increased the replay collision footprint to cover the largest AMR chassis variant and added a start-pose validity check plus swept-segment checks.
- Cargo cartons are explicitly placed on the aisle-facing edge of named rack shelves, move to the assigned robot roof when the trace reports `carrying=1`, and remain at the delivery point after drop-off. Pick/delivery transitions are logged.
- Replay time is measured from scene initialization and resets cleanly when Gazebo simulation time is reset.
- `run_gazebo.sh` now always performs an incremental build, preventing an old existing plugin `.so` from being loaded after source changes.
