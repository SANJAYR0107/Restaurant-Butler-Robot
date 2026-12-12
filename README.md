# GOAT Robotics — Restaurant Butler Robot (ROS 2 Humble Packages)

A modular ROS 2 Humble simulation and task-management stack for an autonomous indoor **Restaurant Butler Robot** operating inside a `12 m x 10 m` restaurant in Gazebo Classic 11 with Nav2 navigation, differential-drive kinematics, 360° 2D LiDAR perception, confirmation/timeout timers, preemptive navigation cancellation, and a pure-Python `tray`-invariant state machine.

---

## 1. Project Overview & Objectives

In a restaurant delivery workflow, autonomous point-to-point navigation alone is insufficient—the robot must handle kitchen pickup verification, absent customers, mid-route cancellations, multi-table deliveries, and unsafe states without ever parking at home while carrying unserved food.

**Core Design Objectives:**
1. Simulate a realistic differential-drive dual-tray delivery robot (`butler_robot`) inside an indoor restaurant environment (`kitchen_counter`, `home_station`, `table_1`, `table_2`, `table_3`, partition walls, dining divider, and corner planters).
2. Localize and navigate autonomously using ROS 2 Nav2 (`map_server`, `amcl`, `planner_server`, `controller_server`, `behavior_server`, `bt_navigator`).
3. Coordinate orders, confirmations, timeouts, partial cancellations, and safe kitchen returns through a single generic `tray` invariant implemented without per-scenario hardcoding.
4. Provide clean ROS 2 operator CLIs (`butler_tools`), a startup readiness gate (`NavReadinessMonitor`), a fast mock navigation server (`MockNavServer`) for deterministic automated testing, and full verification against the 7 official assessment scenarios.

---

## 2. System Architecture & Package Relationships

```text
butler_bringup (restaurant_butler.launch.py)
 ├── butler_navigation (restaurant_map, locations.yaml, nav2_params.yaml, navigation.launch.py)
 │    └── butler_gazebo (restaurant.world, SDF furniture models, sim.launch.py)
 │         └── butler_description (butler_robot.urdf.xacro, gazebo_plugins.xacro, display.launch.py)
 └── butler_core (butler_node, butler_engine, state_machine, navigation_client, readiness_checker,
 │                confirmation_manager, order_manager, mock_nav_server)
 │    ├── butler_interfaces (OrderStatus.msg, DeliverOrder.action, AddOrder, ConfirmStep, CancelTables)
 │    └── butler_navigation (reads locations.yaml, invokes /navigate_to_pose)
 └── butler_tools (butler_order, butler_confirm, butler_cancel, butler_status CLIs)
      └── butler_interfaces
```

### Runtime Interaction Flow

```mermaid
flowchart LR
    CLI["butler_tools CLIs<br/>(butler_order, butler_confirm, butler_cancel, butler_status)"]
    IF["butler_interfaces<br/>(/butler/deliver_order, /butler/confirm, /butler/cancel, /butler/add_order, /butler/status)"]
    BN["butler_core::ButlerNode<br/>(NavReadinessMonitor + MultiThreadedExecutor)"]
    SM["ButlerStateMachine<br/>(Single FIFO Event Queue + Worker Thread)"]
    ENG["ButlerEngine<br/>(Pure Python, Zero ROS Imports, Tray Invariant)"]
    NAV["butler_navigation / Nav2<br/>(AMCL, Planner, Controller, BT Navigator)"]
    MOCK["butler_core::MockNavServer<br/>(Optional use_mock_nav:=true)"]
    GZ["Gazebo Classic 11 + butler_description<br/>(gzserver, diff_drive, ray_sensor)"]

    CLI -->|Action / Service / Topic| IF
    IF -->|ROS 2 DDS| BN
    BN --> SM --> ENG
    BN -->|"/navigate_to_pose"| NAV
    BN -.->|"use_mock_nav:=true"| MOCK
    NAV -->|"/cmd_vel"| GZ
    GZ -->|"/odom, /scan, /clock, /tf"| NAV
    GZ -->|"/clock, /odom, /tf, /get_model_list"| BN
```

---

## 3. Repository Structure & Functionality of Every ROS 2 Package

```text
Restaurant-Butler-Robot/
├── README.md
├── .gitignore
├── butler_interfaces/
├── butler_description/
├── butler_gazebo/
├── butler_navigation/
├── butler_core/
├── butler_tools/
└── butler_bringup/
```

| Package | Build System | Responsibilities & Key Files |
| :--- | :--- | :--- |
| **`butler_interfaces`** | `ament_cmake` | Defines custom ROS 2 message, service, and action contracts in `msg/OrderStatus.msg`, `action/DeliverOrder.action`, and `srv/{AddOrder,ConfirmStep,CancelTables}.srv`. |
| **`butler_description`** | `ament_cmake` | Defines `butler_robot` geometry and inertias (`urdf/butler_robot.urdf.xacro`, `urdf/materials.xacro`), Gazebo Classic plugins (`urdf/gazebo_plugins.xacro`), and standalone URDF inspection launch (`launch/display.launch.py`, `rviz/display.rviz`). |
| **`butler_gazebo`** | `ament_cmake` | Provides the `12 m x 10 m` indoor restaurant world (`worlds/restaurant.world`), 4 custom SDF models (`models/{dining_table,home_station,kitchen_counter,planter_box}`), and simulation spawner (`launch/sim.launch.py`) with WSLg display diagnostics. |
| **`butler_navigation`** | `ament_python` | Holds the `0.05 m/cell` occupancy grid (`maps/restaurant_map.yaml` + `.pgm`), named map waypoints (`config/locations.yaml`), full Humble Nav2 config (`config/nav2_params.yaml`), navigation bringup (`launch/navigation.launch.py`), RViz config (`rviz/nav2.rviz`), and config consistency tests (`test/test_navigation_config_and_readiness.py`). |
| **`butler_core`** | `ament_python` | Implements the delivery decision engine (`butler_engine.py`), threaded FIFO state adapter (`state_machine.py`), main action/service server (`butler_node.py`), non-blocking Nav2 client with cancel watchdog (`navigation_client.py`), 7-check readiness monitor (`readiness_checker.py`), timer confirmation manager (`confirmation_manager.py`), order view (`order_manager.py`), fast test server (`mock_nav_server.py`), YAML defaults (`config/butler_params.yaml`), and `test/`. |
| **`butler_tools`** | `ament_python` | Provides operator and test CLI entry points (`order_cli.py`, `confirm_cli.py`, `cancel_cli.py`, `status_cli.py`) plus CLI/readiness unit tests (`test/test_butler_cli_tools.py`). |
| **`butler_bringup`** | `ament_cmake` | Exposes top-level `launch/restaurant_butler.launch.py` uniting `butler_navigation`/`butler_gazebo` (or `mock_nav_server`) with `butler_core::butler_node` and parameter overrides without duplicate Gazebo/Nav2 instances. |

---

## 4. Important Python Nodes, Classes & Responsibilities

### `butler_core`
- **`butler_core/butler_engine.py` (`ButlerEngine`, `ButlerState`, `OrderEntry`, `EngineSnapshot`)**
  - Contains **zero ROS imports** and accepts an injected `clock_fn`.
  - Owns all authoritative order queues, active batching, table reordering (`_reorder_pending_tables()`), per-location timeouts (`_timeout_for()`), and `tray` membership (`_tray: Set[str]`).
  - Emits explicit side-effect commands (`NavigateAction`, `CancelNavigationAction`, `StartTimerAction`, `CancelTimerAction`, `CompleteOrderAction`) processed by the ROS adapter.
- **`butler_core/state_machine.py` (`ButlerStateMachine`)**
  - Wraps `ButlerEngine` behind an `RLock` (`_lock`), a `queue.SimpleQueue` (`_event_queue`), and a dedicated FIFO worker thread (`_worker`) so confirmation/timeout/cancel/nav callbacks serialize deterministically without concurrent-mutation races.
  - Emits `_on_status_change` snapshots **after** releasing `_lock` to prevent lock-inversion deadlocks with `ButlerNode._pub_lock`.
- **`butler_core/butler_node.py` (`ButlerNode`)**
  - ROS 2 `Node` using `MultiThreadedExecutor(num_threads=4)` and `ReentrantCallbackGroup`.
  - Hosts `/butler/deliver_order` (`DeliverOrder` action server), `/butler/add_order`, `/butler/confirm`, and `/butler/cancel` services.
  - Publishes `/butler/status` (`OrderStatus`) and `/butler/tray_status` (`String` JSON) using `TRANSIENT_LOCAL` QoS and a `ClockType.STEADY_TIME` periodic timer (`2.0 Hz` default) so IDLE status remains observable even if `/clock` pauses.
  - Acquires status snapshots before locking `_pub_lock` in `_publish_periodic_status()` and `_on_status_change()`.
- **`butler_core/navigation_client.py` (`NavigationClient`)**
  - Loads named map poses from `locations.yaml` (`load_locations()`).
  - Performs non-blocking readiness verification (`self._client.server_is_ready()`) before sending `/navigate_to_pose` goals (never blocking the FIFO worker).
  - Handles preemptive cancellation cleanly: holds replacement goals in `_queued_goal` until the canceled goal's result arrives so `bt_navigator` does not abort replacement goals, protected by a configurable watchdog timer (`cancel_result_timeout_sec: 5.0`), a one-time `cancel_goal_async()` retry (`_handle_watchdog_timeout()`), and a safe recovery freeze (`_cancel_failed = True`) if the second timeout expires.
- **`butler_core/readiness_checker.py` (`NavReadinessMonitor`)**
  - Continuously monitors 7 readiness conditions in `'full'` mode (auto-enabled when `use_sim_time=True`; `'action_only'` in mock mode):
    1. Gazebo `/get_model_list` contains `butler_robot`.
    2. Fresh `/clock` heartbeat.
    3. Fresh `/odom` heartbeat.
    4. `TF` transform `odom -> base_footprint`.
    5. `TF` transform `base_footprint -> laser_link`.
    6. `TF` transform `map -> base_footprint`.
    7. `/navigate_to_pose` action server ready + all 6 Nav2 lifecycle nodes (`map_server`, `amcl`, `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`) in `PRIMARY_STATE_ACTIVE`.
- **`butler_core/confirmation_manager.py` (`ConfirmationManager`)**
  - Uses ROS timers inside `begin_wait()` and atomically guards `_active` with an `RLock` between `handle_confirm()` and `_timer_cb()` so a timeout vs. operator confirmation race has strictly one winner.
- **`butler_core/order_manager.py` (`OrderManager`)**
  - Provides table validation (`validate_tables()`) and immutable `OrderSnapshot` mirrors synced via `sync_from_engine()`.
- **`butler_core/mock_nav_server.py` (`MockNavServer`)**
  - Drop-in mock `/navigate_to_pose` action server supporting configurable `arrival_delay_sec`, `fail_count`, and `drop_cancel_count` for fast unit/integration testing (`use_mock_nav:=true`).

### `butler_tools`
- **`butler_tools/order_cli.py` (`butler_order` / `OrderCliNode`)**: Submits `/butler/deliver_order` goals; supports `--scenario` presets (`SCENARIO_PRESETS`), `--tables`, `--confirm-mode`, `--timeout`, `--order-policy`, `--wait-ready`, `--no-wait`, early readiness checks, and automatic `/butler_node` string parameter restore in `finally`.
- **`butler_tools/confirm_cli.py` (`butler_confirm`)**: Calls `/butler/confirm` (`ConfirmStep`) with `--location` (or active stop) and `--reject`.
- **`butler_tools/cancel_cli.py` (`butler_cancel`)**: Calls `/butler/cancel` (`CancelTables`) with `--tables ...` or `--all`.
- **`butler_tools/status_cli.py` (`butler_status`)**: Inspects `/butler/status` once, streams continuously (`--watch`), or checks simulation/Nav2 readiness plus WSLg X11/Wayland GUI health (`--check`).

---

## 5. Custom ROS 2 Interfaces (`butler_interfaces`)

| Interface | File | Fields / Structure |
| :--- | :--- | :--- |
| **Message** | `msg/OrderStatus.msg` | Constants `STATE_IDLE=0` .. `STATE_FAILED=9`; `stamp`, `state`, `state_name`, `current_target`, `ordered_tables[]`, `pending_tables[]`, `delivered_tables[]`, `cancelled_tables[]`, `timed_out_tables[]`, `carrying_food`, `remaining_wait_sec`, `detail`. |
| **Action** | `action/DeliverOrder.action` | **Goal:** `table_ids[]`, `confirm_timeout_sec`<br>**Result:** `success`, `final_state`, `delivered_tables[]`, `cancelled_tables[]`, `timed_out_tables[]`, `summary`<br>**Feedback:** `OrderStatus status`. |
| **Service** | `srv/AddOrder.srv` | **Request:** `table_id`, `order_id` *(auto-generated if empty)* -> **Response:** `accepted`, `order_id`, `message`. |
| **Service** | `srv/ConfirmStep.srv` | **Request:** `location` *(empty confirms active waiting stop)*, `accept` -> **Response:** `accepted`, `message`. |
| **Service** | `srv/CancelTables.srv` | **Request:** `table_ids[]` *(empty array cancels entire active order)* -> **Response:** `accepted`, `cancelled_tables[]`, `message`. |

---

## 6. Robot Description & Sensors (`butler_description`)

Defined in `urdf/butler_robot.urdf.xacro` and `urdf/gazebo_plugins.xacro`:
- **Chassis (`base_footprint -> base_link`):** Cylindrical base (`radius = 0.22 m`, `length = 0.10 m`, `mass = 10.0 kg`) raised `z = 0.06 m` (`wheel_radius`) above `base_footprint`.
- **Differential Drive (`left_wheel_joint`, `right_wheel_joint`):** `wheel_radius = 0.06 m`, `wheel_separation = 0.36 m`, front and rear passive sphere casters (`radius = 0.03 m` at `x = +/- 0.16 m`).
  - Driven by `libgazebo_ros_diff_drive.so` (`update_rate = 50 Hz`, `max_wheel_torque = 20.0 Nm`, `max_wheel_acceleration = 1.5 rad/s^2`) consuming `/cmd_vel` and publishing `/odom` + `odom -> base_footprint` TF.
  - Wheel joints published to `/joint_states` at `50 Hz` by `libgazebo_ros_joint_state_publisher.so`.
- **Serving Column & Dual Trays (`column_link`, `lower_tray_link`, `upper_tray_link`):** Elevated (`column` collision starts above scan plane) so upper trays (`radii = 0.20 m` and `0.19 m`) never obstruct LiDAR rays.
- **2D LiDAR (`laser_link`, `z = 0.12 m` above `base_link`, `0.18 m` above ground):** `libgazebo_ros_ray_sensor.so` (`360` samples over `[-pi, +pi]`, `10 Hz`, range `0.15 m – 12.0 m`, Gaussian noise `stddev = 0.01`) publishing `sensor_msgs/LaserScan` on `/scan`.

---

## 7. Gazebo Simulation & Spawning (`butler_gazebo`)

- **`worlds/restaurant.world`:** `12 m x 10 m` indoor restaurant floor plan containing outer walls (`+/-6.0 m`, `+/-5.0 m`), internal kitchen walls, central dining divider wall, and `model://` SDF instances:
  - `home_station`: `(-4.5, -3.6)`
  - `kitchen_counter`: `(-4.8, 3.3)` *(navigation dock waypoint `kitchen` at `x=-3.40, y=3.30, yaw=3.14159`)*
  - `table_1` at `(0.5, 2.8)`, `table_2` at `(3.5, 0.2)`, `table_3` at `(0.5, -2.8)` *(approach poses `table_1: (-0.55, 2.80)`, `table_2: (2.45, 0.20)`, `table_3: (-0.55, -2.80)` in `locations.yaml`)*
  - `planter_1` at `(3.6, 3.4)`, `planter_2` at `(3.6, -3.4)`
- **`launch/sim.launch.py`:** Launches `gzserver.launch.py` (`pause: 'false'`, `params_file: ''`, `server_required: 'true'`), optional `gzclient.launch.py` (`QT_X11_NO_MITSHM=1`, optional `LIBGL_ALWAYS_SOFTWARE=1`), `robot_state_publisher`, and `gazebo_ros/spawn_entity.py` spawning `butler_robot` at Home `(-4.5, -3.6, 0.02, yaw=0.0)`. Clears `GAZEBO_MODEL_DATABASE_URI` to avoid offline model hang and probes `/mnt/wslg/runtime-dir/wayland-0` via `_check_gui_display()` when GUI is enabled.

---

## 8. Nav2 Configuration & Navigation Flow (`butler_navigation`)

- **Map (`maps/restaurant_map.yaml`):** `resolution = 0.05 m/px`, `origin = [-6.5, -5.5, 0.0]`, trinary occupancy thresholds `0.65 / 0.25`.
- **Localization (`amcl` in `config/nav2_params.yaml`):** Subscribes to `/scan`, `set_initial_pose: true` aligned to `(-4.50, -3.60, 0.0)` so `map -> odom` converges immediately on startup.
- **Global & Local Planning:** `NavFn` (`GridBased`, `use_astar: true`) + DWB `FollowPath` (`max_vel_x = 0.35 m/s`, `xy_goal_tolerance = 0.18 m`, `yaw_goal_tolerance = 0.20 rad`).
- **Costmaps:** Both local (`odom`) and global (`map`) costmaps use `robot_radius = 0.24 m`, `inflation_radius = 0.42 m`, and `/scan` laser obstacle layer.
- **Launch (`launch/navigation.launch.py`):** Starts `sim.launch.py` when `use_gazebo:=true`, invokes `nav2_bringup/launch/bringup_launch.py` (`slam:=False`, `autostart:=true`, `use_composition:=False`), and launches `rviz2` with `rviz/nav2.rviz`.

---

## 9. Butler State Machine & Order Processing

All 10 states in `ButlerState` (`OrderStatus.msg`):
- `IDLE (0)` -> `GOING_TO_KITCHEN (1)` -> `WAITING_KITCHEN_CONFIRM (2)` -> `GOING_TO_TABLE (3)` -> `WAITING_TABLE_CONFIRM (4)` -> `RETURNING_TO_KITCHEN (5)` -> `RETURNING_HOME (6)` -> terminal `COMPLETED (7)` / `CANCELLED (8)` / `FAILED (9)` -> `IDLE (0)`.

**Order Processing & Batching (`butler_engine.py`):**
- Single orders enter via `/butler/deliver_order` (`start_order()`).
- Additional mid-trip orders enter via `/butler/add_order` (`add_order()`):
  - Accepted during `GOING_TO_KITCHEN` or `WAITING_KITCHEN_CONFIRM`: **join the active kitchen pickup batch** (kitchen confirmation is the exact batch cutoff).
  - Accepted after kitchen pickup: **enter `_next_queue`**, automatically starting a new trip once the robot returns `IDLE` at home (`start_queued_batch()`).
  - Unknown tables, duplicate explicit `order_id`s, and already-active tables are rejected.
- Table visit order follows `table_order_policy`: `'shortest'` (permutation tour over `locations.yaml` starting from `kitchen`) or `'received'` (FIFO).

---

## 10. Confirmation, Timeout, Food Handling & Cancellation Logic

### The Generic `tray` Invariant
Instead of per-scenario conditional trees, every decision derives from one invariant inside `ButlerEngine`:
> **`tray` = set of undelivered table IDs picked up at the kitchen.**

1. **Confirmation Policies (`confirm_mode`):** `manual` (default; confirm kitchen & tables), `auto` (automatic pickup & delivery), `kitchen_only` (confirm kitchen, auto table delivery), `table_only` (auto kitchen pickup, confirm tables). Per-location timeouts come from `kitchen_timeout_sec` and `table_timeout_sec` (`15.0 s` default in `butler_params.yaml`), overridden when `DeliverOrder.Goal.confirm_timeout_sec > 0`.
2. **Pickup (`_complete_kitchen_pickup()`):** Active pending tables enter `_tray`. Before pickup, `_tray` is empty; kitchen timeout or rejection leaves `_tray` empty and routes straight to `RETURNING_HOME` (`FAILED`).
3. **Delivery / Timeout (`_complete_table_delivery()`, `_resolve_unconfirmed()`):**
   - Confirmed table delivery removes that table from `_tray`.
   - Table confirmation timeout or rejection **keeps that table in `_tray`**, records it in `timed_out_tables`, and proceeds to the next pending table.
4. **End-of-Route Check (`_advance_after_stop()`):** When no active pending tables remain:
   - If `_tray` is non-empty -> `RETURNING_TO_KITCHEN` (unload) -> `RETURNING_HOME`.
   - If `_tray` is empty -> `RETURNING_HOME` directly (skips unnecessary kitchen trip).
5. **Cancellation (`on_cancel()` / `_apply_cancel()`):**
   - Full order cancel before pickup (`GOING_TO_KITCHEN` / `WAITING_KITCHEN_CONFIRM`) -> preempt Nav2 goal -> `_tray` is empty -> `RETURNING_HOME` (`CANCELLED`).
   - Full order cancel after pickup (`GOING_TO_TABLE`) -> preempt Nav2 goal -> `_tray` is non-empty -> `RETURNING_TO_KITCHEN` -> `RETURNING_HOME` (`CANCELLED`).
   - Specific table cancel (`--tables table_2`): if already delivered, rejected (`accepted=False`); if waiting at that table, leaves item on `_tray` and advances; if pending mid-route, removes from pending (never navigates to `table_2`) while retaining picked-up food on `_tray` for post-delivery kitchen unload.
6. **Nav2 Retry (`max_nav_retries: 1`):** Retries an aborted navigation leg once before applying fallback routing (`tray` check) so the robot never hangs.

---

## 11. Official Assessment Scenarios vs. Internal Test Variants

The official assessment defines **exactly 7 scenarios** (only Scenario `3` has subcases `3a` and `3b`). Internally, `butler_order --scenario <id>` provides **10 internal execution presets** (`1, 2a, 2b, 3a, 3b, 4a, 4b, 5, 6, 7`) so parameterized sub-paths of Scenarios `2` and `4` can be launched independently without changing ROS interfaces or robot logic.

### Mapping Table

| Official Assessment Scenario | Internal Execution Variant(s) |
| :--- | :--- |
| **Scenario 1** (Normal delivery) | `1` |
| **Scenario 2** (Confirmation timeout) | `2a` + `2b` |
| **Scenario 3a** (Kitchen timeout) | `3a` |
| **Scenario 3b** (Table timeout after food pickup) | `3b` |
| **Scenario 4** (Cancellation) | `4a` + `4b` |
| **Scenario 5** (Multiple successful deliveries) | `5` |
| **Scenario 6** (Table timeout with remaining deliveries) | `6` |
| **Scenario 7** (Cancel one table & continue) | `7` |

### Official Scenarios Explained (with Execution Commands)

1. **Scenario 1 — Normal Delivery** (`--scenario 1`):
   - *Behavior:* `home -> kitchen` (auto pickup) `-> table_1` (auto delivery) `-> home`; no confirmations needed; `COMPLETED (7)`, `delivered=['table_1']`.
   - *Command:* `ros2 run butler_tools butler_order --scenario 1`
2. **Scenario 2 — Confirmation Timeout** (Internal Variants `2a` + `2b`):
   - *Behavior:* Robot travels from `home` and waits unattended at either the kitchen (`2a`) or table (`2b`) until timeout, then returns home (`FAILED (9)`).
   - *Commands:*
     - Kitchen wait (`2a`, `manual`, direct `home`): `ros2 run butler_tools butler_order --scenario 2a --timeout 8.0` *(omit `butler_confirm`)*
     - Table wait (`2b`, `table_only`, auto kitchen pickup -> `table_1` timeout -> `kitchen` unload -> `home`): `ros2 run butler_tools butler_order --scenario 2b --timeout 8.0` *(omit `butler_confirm`)*
   - *Coverage note:* `2a` (`manual`) and `2b` (`table_only`) exercise both wait locations under separate `confirm_mode` settings; because `2b` auto-picks up food, food safety routes it via `kitchen` to unload before `home`.
3. **Scenario 3 — Kitchen Timeout (`3a`) & Table Timeout After Receiving Food (`3b`)**:
   - **`3a` (Kitchen timeout):** `home -> kitchen` -> timeout -> direct `home`; `table_1` is never visited and `tray` stays empty (`FAILED (9)`).
     - *Command:* `ros2 run butler_tools butler_order --scenario 3a --timeout 8.0`
   - **`3b` (Table timeout after food pickup):** `home -> kitchen` (manual confirm) `-> table_2` -> timeout -> `kitchen` (unload `table_2`) `-> home` (`FAILED (9)`, `timed_out=['table_2']`).
     - *Commands:* `ros2 run butler_tools butler_order --scenario 3b --timeout 15.0`, then run `ros2 run butler_tools butler_confirm --location kitchen` when `WAITING_KITCHEN_CONFIRM`.
4. **Scenario 4 — Cancellation** (Internal Variants `4a` + `4b`):
   - **`4a` (Cancel while going to table):** Preempts Nav2 goal mid-route toward `table_1`, awaits cancel ack, returns via `kitchen` to unload `tray`, then `home` (`CANCELLED (8)`, `cancelled=['table_1']`).
     - *Commands:* `ros2 run butler_tools butler_order --scenario 4a`, then `ros2 run butler_tools butler_cancel --all` during `GOING_TO_TABLE`.
   - **`4b` (Cancel while going to kitchen):** Preempts Nav2 goal mid-route toward `kitchen`, awaits cancel ack, returns directly `home` (`CANCELLED (8)`, `cancelled=['table_1']`).
     - *Commands:* `ros2 run butler_tools butler_order --scenario 4b`, then `ros2 run butler_tools butler_cancel --all` during `GOING_TO_KITCHEN`.
5. **Scenario 5 — Multiple Successful Deliveries** (`--scenario 5`):
   - *Behavior:* `home -> kitchen -> table_1 -> table_2 -> table_3 -> home`; empty `tray` skips returning to kitchen (`COMPLETED (7)`, `delivered=['table_1', 'table_2', 'table_3']`).
   - *Command:* `ros2 run butler_tools butler_order --scenario 5` *(or `--tables table_1 table_2 table_3 --confirm-mode manual --timeout 20.0` with `butler_confirm` at each stop)*.
6. **Scenario 6 — Timeout at One Table, Continue Remaining Deliveries** (`--scenario 6`):
   - *Behavior:* `table_1` times out (`tray` retains `table_1`), delivers `table_2` and `table_3`, then returns via `kitchen` to unload `table_1` before `home` (`COMPLETED (7)`, `delivered=['table_2', 'table_3']`, `timed_out=['table_1']`).
   - *Commands:* `ros2 run butler_tools butler_order --scenario 6 --timeout 15.0`; skip `table_1`, then confirm `table_2` & `table_3` via `butler_confirm --location table_2` / `table_3`.
7. **Scenario 7 — Cancel One Table & Continue Remaining Deliveries** (`--scenario 7`):
   - *Behavior:* Cancels `table_2` mid-route (`butler_cancel --tables table_2`), skips `table_2`, delivers `table_1` and `table_3`, unloads `table_2` at `kitchen`, returns `home` (`COMPLETED (7)`, `delivered=['table_1', 'table_3']`, `cancelled=['table_2']`).
   - *Commands:* `ros2 run butler_tools butler_order --scenario 7 --timeout 20.0`, then `butler_cancel --tables table_2`, then `butler_confirm --location table_1` and `table_3`.

---

## 12. Installation & Dependencies

- **Target Platform:** Ubuntu 22.04 LTS (native or WSL2), ROS 2 Humble (`ros-humble-desktop`), Python 3.10, Gazebo Classic 11 (`ros-humble-gazebo-ros-pkgs`), Nav2 (`ros-humble-navigation2`, `ros-humble-nav2-bringup`).
- Install missing dependencies automatically via `rosdep`:
  ```bash
  source /opt/ros/humble/setup.bash
  cd ~/ros2_ws
  rosdep update
  rosdep install --from-paths src --ignore-src -r -y
  ```

---

## 13. Workspace Build Instructions

Clone the package repository into your ROS 2 workspace `src/` folder and build:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/SANJAYR0107/Restaurant-Butler-Robot.git Restaurant-Butler-Robot

cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

*(Building individual packages preserves the dependency order: `butler_interfaces`, `butler_description`, `butler_gazebo`, `butler_navigation`, `butler_tools`, `butler_core`, `butler_bringup`.)*

---

## 14. Simulation Launch Instructions

Source ROS 2 Humble and workspace overlays in every terminal:
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

| Launch Mode | Command |
| :--- | :--- |
| **Full Simulation + Nav2 + RViz2 + Butler** | `ros2 launch butler_bringup restaurant_butler.launch.py` |
| **Headless Gazebo + Nav2 + Butler (no GUI)** | `ros2 launch butler_bringup restaurant_butler.launch.py gazebo_gui:=false use_rviz:=false` |
| **Software OpenGL GUI Fallback (WSL2/Mesa)** | `ros2 launch butler_bringup restaurant_butler.launch.py software_gl:=true` |
| **Fast Mock Navigation Mode** | `ros2 launch butler_bringup restaurant_butler.launch.py use_mock_nav:=true mock_delay_sec:=0.15` |
| **URDF Inspection Only** | `ros2 launch butler_description display.launch.py` |

Wait for full startup readiness before submitting orders:
```bash
ros2 run butler_tools butler_status --check
ros2 run butler_tools butler_status --watch
```

---

## 15. Testing Methodology & Actual Observed Results

*(Automated tests, static checks, and headless live Gazebo + Nav2 runs are reported separately from desktop GUI rendering.)*

| Verification Category | Scope & Method | Actual Observed Result |
| :--- | :--- | :--- |
| **`colcon build --symlink-install`** | All 7 workspace packages | **PASS** (`Summary: 7 packages finished [50.2s]`, exit `0`) |
| **`colcon test` & `colcon test-result --all --verbose`** | `butler_core` (`60`), `butler_navigation` (`3`), `butler_tools` (`6`) using pure-Python engine, `MockNavServer`, readiness mocks, `100 Hz` lock-inversion stress tests, cancel watchdog tests, and CLI tests | **PASS** (`69 tests, 0 errors, 0 failures, 0 skipped`) |
| **`python3 -m pytest -v src/butler_core/test src/butler_navigation/test src/butler_tools/test`** | Direct pytest run across all 13 test files | **PASS** (`69 passed in 44.55s`) |
| **`ament_flake8 src/`** | Python style check over all `35` source & test `.py` files | **PASS** (`35 files checked`, `No problems found`) |
| **`ament_xmllint`** | `7` `package.xml`, `3` `.xacro`, `4` `.sdf`, `4` `model.config`, `1` `.world` | **PASS** (`19` files valid, `No problems found`) |
| **Live Headless Gazebo Classic 11 + Nav2** (`gazebo_gui:=false use_rviz:=false`) | Real `gzserver` physics, `diff_drive`, `/scan`, AMCL, `bt_navigator`, `controller_server`, `planner_server` across all 10 internal variants (`1, 2a, 2b` in `task-2015`; `3a, 3b, 4a, 4b, 5, 6, 7` in `task-2156`) | **PASS** (`rc=0`, routes & `delivered`/`cancelled`/`timed_out` lists matched expected behavior, final `dist_to_home <= 0.175 m`, `responsive=True` after each scenario, `SIGINT` `launch_rc=0`, `0` `Destroyable` errors, `0` orphan processes) |
| **Desktop GUI Rendering (`gzclient` / `rviz2`)** | Visual window rendering on Windows WSLg desktop | **Not executed** in post-deadlock-fix live tests (`gazebo_gui:=false use_rviz:=false` used; earlier `butler_status --check` reported `DISPLAY=:0 wayland_responsive=True`) |

---

## 16. Known Limitations & Future Improvements

### Known Limitations
- **Desktop GUI not re-verified post-fix:** Live regression after the deadlock fix ran headless (`gazebo_gui:=false use_rviz:=false`).
- **Scenario 2 requires two parameter presets:** Unattended kitchen (`2a`, `manual`) and unattended table (`2b`, `table_only`) run under separate `confirm_mode` presets, and `2b` returns via `kitchen` to unload picked-up food.
- **Cancel watchdog uses ROS clock (`NavigationClient._start_cancel_watchdog_locked()`):** If `/clock` freezes mid-cancel (e.g., `gzserver` crash), the cancel watchdog timer would pause alongside ROS time (unlike `ButlerNode`'s `STEADY_TIME` status timer).
- **Euclidean `'shortest'` table tour:** Uses straight-line distances between `locations.yaml` coordinates rather than geodesic Nav2 planner path lengths.
- **In-memory queues:** Mid-trip queued orders (`/butler/add_order`) are held in memory inside `ButlerEngine` and do not persist across node restarts.

### Future Improvements *(Not Yet Implemented)*
- Switch `NavigationClient` cancel watchdog timer to `ClockType.STEADY_TIME`.
- Query `/compute_path_to_pose` path lengths for obstacle-aware multi-table tour sorting.
- Persist order history and active queues to SQLite across restarts.
- Add multi-robot namespacing and a web dashboard over `rosbridge_suite`.
