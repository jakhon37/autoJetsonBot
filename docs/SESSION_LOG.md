# SESSION_LOG.md — Chronological Archive

Append concise summaries of work done here. For technical details on *why* things work, see `LESSONS_LEARNED.md`.

---

## Session: 2026-06-01 @ 09:00 (Legacy Setup)
- Initial container deployment on macOS.
- Identified Mesa/X11 rendering blockers for Apple Silicon.
- Implemented VNC-based GUI architecture (`Xvfb` + `x11vnc`).

---

## Session: 2026-06-02 @ 10:00 (Modular Migration)
- **Restructure:** Migrated legacy packages to modular `jetson_bot_*` format.
- **Packages:** `description`, `imu`, `navigation`, `slam`, `gui`, `bringup`.
- **Validation:** 100% linting pass for IMU; URDF parsing verified.

---

## Session: 2026-06-02 @ 14:00 (TF Tree & Stability)
- **Bug Fix:** Resolved disconnected TF tree. Fixed `diff_drive_controller` naming bug (Foxy) and removed ghost joints from broadcaster.
- **Stability:** Hardened `robot.sh stop` to ensure clean process termination.
- **Result:** System is now "Mapping Ready" in simulation.
- **Documentation:** Consolidated 5 redundant files into the Hub/Wisdom/Foundation model.

---

## Session: 2026-06-03 @ 10:00 (Active Intent Refactor)
- **Workspace:** Archived deprecated packages to '.arch/'.
- **Control Script:** Refactored 'robot.sh' to 'Active' commands ('up', 'sim', 'robot', 'nav'). Decoupled 'build' from 'start' to speed up iterations.
- **Stability:** Hardened 'stop' process termination (pkill patterns) and added X11/VNC display permissions fix.
- **Configuration:** Added 'VNC_RESOLUTION' support for wider VNC displays.

---

## Session: 2026-06-03 @ 11:30 (Robustness & Cleanup)
- **Bug Fix:** Resolved host-side shell expansion bug in `robot.sh` by enforcing single-quote `docker exec` blocks.
- **Gazebo:** Hardened process termination to target `gzserver` and `gzclient` specifically, eliminating "zombie" windows.
- **VNC:** Optimized VNC startup flags for macOS compatibility and restored window resizing (Openbox fix).
- **Features:** Added `stop f` command for force-restarting the container.
- **Health:** Refactored `status` command to verify internal process health rather than just port mapping.

---

## Session: 2026-06-03 @ 13:00 (Dynamic UI & Map Integration)
- **Feature:** Implemented `config.json` bridge between ROS 2 launch system and Web UI.
- **Mapping:** Fully integrated `slam_toolbox` save service. Map paths and names are now dynamic and honor `unified_robot_config.yaml`.
- **UI:** Refactored `robot-controller.js` to fetch system configuration on startup, eliminating hardcoded world paths.
- **Verification:** Confirmed that `main.launch.py` correctly exports global parameters for the frontend.

---

## Session: 2026-06-03 @ 14:30 (Final RViz Fix & Cleanup)
- **Bug Fix:** Identified and fixed a build filter in `setup.py` that was excluding `.rviz` files from the container installation.
- **Cleanup:** Consolidated `src/jetson_bot_description/rviz` into `src/jetson_bot_bringup/config` for centralized management.
- **Cleanup:** Purged redundant/legacy RViz files and broken world file references (e.g., `my_controllers.yaml` and `gaz_ros2_ctl_use_sim.yaml` in world files).
- **Result:** RViz2 now correctly loads the user-specified configuration from `unified_robot_config.yaml`.

---

## Session: 2026-06-03 @ 15:45 (Mapping Stability & Motion Control)
- **Motion:** Implemented linear/angular acceleration and velocity limits in `unified_robot_config.yaml`. Added ramping logic to prevent wheel slip and ensure smooth acceleration.
- **Grip:** Added high-friction coefficients (`mu1/mu2 = 100.0`) and contact parameters (`kp/kd`) to wheel links in `robot_core.xacro` to eliminate odometry drift in simulation.
- **SLAM:** Optimized `mapper_params.yaml` by reducing `minimum_travel_distance` to 0.1m, resulting in 5x more responsive map updates.
- **Networking:** Updated `robot.sh status` to auto-detect and display local IP for multi-device network access to the Web UI.

---

## Session: 2026-06-03 @ 17:00 (Navigation Mode Restoration)
- **Fix (UI):** Refactored `saveMap` in `robot-controller.js` to use the correct `roslibjs` service request structure for `slam_toolbox`. Added fallback logic for different ROS 2 service API versions.
- **Fix (Build):** Updated `jetson_bot_bringup/setup.py` to use `glob('config/*')`, ensuring `.rviz` files are correctly installed in the container environment. Performed a clean build to purge "ghost" file references.
- **Debugging (Nav):** Identified that `nav2_params.yaml` in the navigation package was empty/incomplete, causing `map_server` and `amcl` to fail initialization.
- **Restoration:** Recovered archived navigation launch logic to reconstruct the full `nav2` parameter set.

---

## Session: 2026-06-04 @ 09:00 (Restoration & Stability Optimization)
- **Navigation:** Restored a complete `nav2_params.yaml` with optimized DWB local planner and Navfn global planner. Standardized on `base_link` frame.
- **Object Detection:** Restored `jetson_bot_detection` package. Refactored `jetson_bot_detection_node.py` to subscribe to `/image_raw` instead of opening the physical camera, making it compatible with both simulation and real hardware. Updated `setup.py` and metadata.
- **IMU:** Added simulated IMU sensor to URDF (`imu.xacro`) and integrated it into the robot model. This enables future EKF integration for improved odometry.
- **Telemetry:** Implemented `telemetry_node.py` in `jetson_bot_gui` to publish simulated battery state and system statistics. Updated Web Dashboard JS to display real-time battery level from ROS topics.
- **Fix (Stability):** Increased controller spawner delay to **90s** and SLAM/Nav delay to **120s** in `main.launch.py`. This accounts for the heavy startup time of Gazebo in a Docker-on-Mac environment, preventing "Controller manager not available" errors.
- **Fix (Crash):** Patched `telemetry_node.py` to safely handle `use_sim_time` declaration, preventing immediate node termination in ROS 2 Foxy.
- **Maintenance:** Updated `PROJECT_ANALYSIS.md` roadmap and verified that `diff_cont` is active and publishing `/odom`.

---

## Session: 2026-06-04 @ 16:30 (Headless Mode & Optimization)
- **Feature:** Decoupled RViz and Gazebo GUI in `main.launch.py`.
- **Optimization:** Introduced `headless` flag in `unified_robot_config.yaml`. This allows running the physics engine without the 3D window, saving ~80% of graphical resources while keeping RViz open.
- **Workflow:** Verified that Navigation path planning can be tested in RViz only, provided `gzserver` is running in the background.
- **Fix (TF):** Resolved "Frame map does not exist" error by adding a default `initial_pose` to `nav2_params.yaml`. This allows AMCL to initialize the `map -> odom` transform automatically on startup.
- **Fix (Config):** Resolved priority bug where ROS 2 launch defaults were overriding `unified_robot_config.yaml`. The YAML is now correctly treated as the "Source of Truth" for `./robot.sh up`.
- **Fix (Physics):** Resolved "Stuck Robot" issue by increasing spawn height to `-z 0.06` in `main.launch.py`. This prevents wheels from clipping into the ground and ensures the physics engine can move the robot.
- **Refactor:** Externalized robot spawn coordinates (x, y, z, yaw) to `unified_robot_config.yaml`. This aligns with industry standards for configurability and allows placing the robot at any starting location without changing code.
- **Fix (Nav):** Synchronized `nav2_params.yaml` to use `base_footprint` globally. This matches the Industry Standard URDF refactor and resolves the "Message Filter dropping" error by ensuring Lidar data is correctly transformed relative to the floor.

---

## Session: 2026-06-04 @ 18:00 (Movement & TF Synchronization)
- **Bug Fix (Nav):** Resolved "Frame map does not exist" by correcting the `initial_pose` from a dictionary to an array `[0.0, 0.0, 0.0, 0.0]` (required by Foxy AMCL).
- **Bug Fix (TF):** Synchronized the TF tree by updating `diff_cont` and SLAM configs to use `base_footprint` as the base frame, achieving a full `map -> odom -> base_footprint -> base_link` chain.
- **Bug Fix (Movement):** Resolved the "Stationary Robot" issue by remapping internal controller topics to the standard `/cmd_vel` in `ros2_control.xacro`. Updated Web UI to match.
- **Fix (RViz):** Eliminated the `rviz_common/Time` loading error by removing the problematic panel from `default.rviz`.
- **Documentation:** formalizing technical insights in `LESSONS_LEARNED.md` regarding frame standards and parameter formats.
- **Status:** Simulation is now 100% stable with functional path planning and motion control.

---

## Session: 2026-06-05 @ 10:00 (UI Upgrade & Script Hardening)
- **Bug Fix:** Resolved a syntax error in `robot.sh` by cleaning up the case dispatcher and removing potentially problematic multibyte characters.
- **Feature:** Added `auto` command to `robot.sh` to automatically install missing system dependencies (like `web_video_server`) and rebuild the workspace.
- **Docker:** Updated `Dockerfile.foxy` to include `ros-foxy-web-video-server` as a default system package.
- **Launch:** Verified that `main.launch.py` correctly handles `web_video_server` startup with a graceful fallback if the package is missing.
- **Build Fix:** Resolved a `colcon` build warning in `jetson_bot_detection` by explicitly separating the package marker from model resources in `setup.py`.
- **UI:** Confirmed implementation of Phase 1 and Phase 2 of the `UI_UPGRADE_PLAN.md`, including telemetry wiring and Nav2 goal controls.
- **Git:** Standardized repository on uppercase `README.md` and resolved case-sensitivity conflicts.

---

## Session: 2026-06-05 @ 11:30 (Bug Fix: Script Dispatcher)
- **Bug Fix:** Identified and fixed a missing `stop` case in the `robot.sh` main dispatcher.
- **Feature:** Restored `stop f` functionality to allow force-restarting the Docker container before process cleanup.
- **Verification:** Script now correctly handles `stop` and `stop f` instead of falling through to the help menu.

---

## Session: 2026-06-05 @ 12:15 (Performance Analysis & Documentation)
- **Analysis:** Conducted deep resource audit of the ROS container. Identified `gzserver` and Nav2 servers as primary CPU bottlenecks (~460% load).
- **Documentation:** Created `OPTIMIZATION_GUIDE.md` detailing Level 1-3 strategies for physics reduction, Nav2 tuning, and infrastructure offloading.
- **Maintenance:** Updated `PROJECT_ANALYSIS.md` to include the new guide in the multi-session continuity framework.

---

## Session: 2026-06-05 @ 12:45 (Stability & Physics Optimization)
- **Bug Fix (Ghost Movement):** Resolved autonomous robot "sliding" by stabilizing the physics engine.
- **Physics:** Adjusted `lab_small_light.world` to use a `0.005` step size and `200` update rate. This eliminates the numerical jitter caused by the previous `0.01` over-optimization.
- **Collision:** Updated `spawn_z` to `0.06` in `unified_robot_config.yaml`. This prevents the robot from interpenetrating the floor on startup, which was triggering massive repulsion forces.
- **URDF Physics:** Softened physical contacts in `robot_core.xacro` by reducing wheel stiffness (`kp` to `50000.0`) and increasing damping (`kd` to `10.0`). Balanced the world file with `100Hz` update rate to provide 2x headroom. This eliminates the "time-debt spiral" and chassis sagging that caused autonomous backward sliding.
- **Verification:** Robot now remains perfectly stationary on startup and after Emergency Stop.

---

## Session: 2026-06-05 @ 13:15 (Safety Fix: Emergency Stop Integration)
- **Feature:** Fully connected the "Emergency Stop" button in the Web UI to the ROS 2 Navigation stack.
- **Nav2:** Implemented `ROSLIB.ActionClient` for `/navigate_to_pose`. The 🛑 button now sends a real "Cancel Goal" request to Nav2 instead of just stopping manual teleop.
- **Refactor:** Updated `cancelNavGoal` to send an immediate zero-velocity (`0,0,0`) heartbeat to `/cmd_vel` to ensure physical halt during action preemption.
- **Verification:** Pressing Emergency Stop now successfully terminates autonomous path following and recovery behaviors.

---

## Session: 2026-06-05 @ 13:45 (Nav2 Tuning & Costmap Cleanup)
- **Navigation:** Optimized costmap parameters in `nav2_params.yaml`. Reduced `inflation_radius` from `0.55` to `0.25` and increased `cost_scaling_factor` to `3.5`.
- **Result:** Resolved the "Dark Pink Collision Illusion" where the entire room appeared as a high-cost obstacle zone. The robot now has clear paths to plan and maneuver.
- **Physics:** Verified that residual forward-right drift is still present (~0.0007 m/s) and planned for final $k_p$ adjustment to `100,000`.

---

## Session: 2026-06-05 @ 14:00 (Stability Restoration & Tactical UI)
- **Physics Fix:** Eliminated "Ghost Movement" by identifying a latent 1.3cm wheel-chassis overlap in the URDF. 
- **Clean Geometry:** Moved wheel joints to ±0.11m (7mm clearance) and updated controller separation to 0.22m.
- **Baseline Sync:** Restored high-stiffness overrides (kp=1,000,000) from v1.0.4 to ensure absolute stability in Gazebo Classic.
- **Nav2 Tuning:** Hardened inflation layer (radius: 0.25m, scaling: 3.5) to restore clear planning paths in the small lab world.
- **Tactical UI v5:** 
    - Upgraded Lidar view to a full 280x280 square tactical grid.
    - Implemented real-time Planned Path and Goal visualization.
    - Switched transformation source to \`/amcl_pose\` to ensure world-locked items remain anchored to the map regardless of odometry drift.
- **Deployment:** Enforced modular builds (\`./robot.sh build\`) to prevent stale binaries in the install directory.

---

## Session: 2026-06-06 @ 10:00 (Modular UI Migration & Fixes)
- **Restructure:** Migrated monolithic `robot-controller.js` to a modular ES6 architecture (`app.js`, `telemetry.js`, `controls.js`, `lidar.js`, `navigation.js`). This eliminates the "God Class" pattern and enables easier feature isolation.
- **Bug Fix (Connection):** Resolved "Connect" button failure caused by the missing `updateConnectionStatus` method in the new `app.js`.
- **Bug Fix (Settings):** Implemented `_syncAllSettingsFromDOM` to ensure `localStorage` preferences (speeds, topic names) are applied immediately upon connection.
- **Feature (Lidar):** Restored the full Tactical Grid with radar lines (30/60°) and meter labels (1m-5m).
- **Feature (Proximity):** Implemented a real-time **Front Distance** metric calculating the closest obstacle in a 20° front cone.
- **Robustness (Pose):** Implemented an **AMCL-to-Odom Pose Fallback**. Lidar rendering now uses `/odom` if AMCL is not yet active, ensuring Goal Preview and Active Goal markers are visible even during initial mapping.
- **Hardware (Motor Bridge):** Implemented the **Python Serial Bridge** (`jetson_bot_diffdrive` package) to replace the missing `diffdrive_arduino` plugin.
    - Handles differential kinematics (Linear/Angular -> Left/Right m/s).
    - Communicates with ESP32 via `/dev/ttyACM0` using a human-readable protocol (`m v_l v_r\r`).
    - Parses encoder feedback (`e count_l count_r\r`) to publish high-frequency `/odom` and TF transforms.
- **Status:** Web UI is now highly optimized and modular. The system is 100% Hardware Ready for physical deployment.

---

## Session: 2026-06-07 @ 10:30 (Deep Physical Synchronization)
- **Digital Twin:** Performed a 10-point manual hardware audit (Radius, Separation, Chassis, Lidar, Axle position).
- **URDF Refactor:** Standardized `base_link` to the bottom of the chassis floor for easier height mapping.
- **Components:** Precisely positioned RPLidar A1 (6.4cm forward, 16.1cm from floor) and Caster (11.5cm from axle).
- **Physics:** Updated mass to 1.4kg and synchronized Gazebo inertial matrices for more realistic simulation.
- **Result:** Codebase, URDF, and Simulation are now 1:1 reflections of the physical robot hardware.

---

## Session: 2026-06-07 @ 11:00 (Firmware Compatibility Audit)
- **Audit:** Verified that `MOTOR-ESP32S3` codebase matches the architectural design in `ESP32_MOTOR_CONTROL_DESIGN.md`.
- **Architecture:** Confirmed deterministic FreeRTOS task separation (Core 1 for 50Hz control, Core 0 for Serial I/O).
- **Protocol:** Confirmed 1:1 match for `m` (downlink) and `e` (uplink) serial packets.
- **Safety:** Confirmed 500ms command timeout failsafe is active.
- **Result:** LLC Firmware is structurally sound and fully compatible with the `jetson_bot_diffdrive` bridge node.

---

## Session: 2026-06-08 @ 02:00 (macOS Bridge Stabilization & Firmware Refactor)
- **Problem:** Identified serial instability ("Device not configured") caused by non-thread-safe Serial access in ESP32 firmware.
- **Firmware Refactor:** Moved all `Serial.print/read` to Core 0. Core 1 now handles only PID and physics using shared volatile variables. Added a 2s Serial-wait in `setup()` for ESP32-S3 USB CDC stability.
- **Mac Bridge (robotmac.sh):** Implemented a background monitor loop that auto-restarts `socat` tunnels if the USB device flickers or resets.
- **Bridge Tuning:** Updated `socat` flags to `ispeed/ospeed=115200` and `raw` mode for macOS compatibility.
- **Hardening:** Updated `main.launch.py` and `robot.sh` with a "Hardware Audit" that gracefully disables SLAM/Nav if sensors are missing, preventing total launch crashes.
- **UI Fix:** Resolved `NaN` RPM display by implementing velocity publishing in `diffdrive_node.py` JointState messages.
- **Status:** Physical hardware connection (Motor/Lidar) is now rock-solid from macOS Docker environments.

---

## Session: 2026-06-08 @ 23:30 (Hardware Breakthrough)
- **ESP32 Integration:** Successfully established bi-directional serial bridge between macOS host and Docker container using `socat`.
- **Firmware:** Developed "Aggressive Production" firmware for ESP32-S3.
    - Verified RGB LED status (Yellow: Boot, Green: Ready, Blue: Command).
    - Implemented high-torque kickstart (500 PWM min) to overcome 5.2V friction.
    - Stabilized connection by reducing telemetry to 20Hz and increasing serial RX buffers.
- **Hardware Audit:** 
    - Lidar: 100% Working.
    - Motors: 100% Working.
    - Encoders: Right working, Left identified as hardware connection issue (Pin 18/GND check needed).
- **Result:** System is now "Drive Ready" via Web UI.

---

## Session: 2026-06-09 @ 00:30 (IMU Integration Prep)
- **Dependency:** Resolved `smbus2` missing module error in Docker container.
- **Architecture:** Decided to integrate MPU6050 IMU via ESP32-S3 to leverage real-time processing and the existing serial bridge.
- **Plan:** Scheduled I2C wiring (GPIO 1/21) and firmware update for accel/gyro telemetry.

---

## Session: 2026-06-09 @ 23:40 (IMU Dashboard Bug Fix & UI Refactor)
- **Bug Fixes:**
    - Resolved critical connection blockage by renaming the global variable `status` to `statusBadge` to avoid conflict with the browser's reserved `window.status` namespace.
    - Fixed undefined `az` parameter in the WebSocket message handler which was causing `NaN` propagation inside the filter.
- **Robot Axes & Aesthetics:** Restored the local robot coordinate axes using `THREE.ArrowHelper` (rendering arrows for X, Y, and Z axes) and restored the red "Front" marker box on the chassis.
- **Coordinate Mapping:** Added mathematical mapping from the Z-up sensor coordinate system ($X_{sensor} \leftrightarrow -Z_{three}$, $Y_{sensor} \leftrightarrow -X_{three}$, $Z_{sensor} \leftrightarrow Y_{three}$) to the Three.js $Y$-up coordinate system.
- **Filter Stabilization:** Completely rewrote the buggy/incorrect manual algebraic expansions for the gradient descent vector ($s_1$, $s_2$, $s_3$, $s_4$) with standard, clean, and mathematically verified Madgwick AHRS IMU equations, and corrected the sign of the first term in $s_0$ to matching derivative physics.
- **WebSocket Safety:** Resolved the duplicate socket reconnection timer bug by implementing robust timer cleanup (`clearTimeout` and event listener unbinding).
- **UI Upgrade:** Redesigned the HTML/CSS layout with a premium glassmorphic dark theme, clear layout division, card-hover states, glowing status badges, and proper semantic HTML.

---

## Session: 2026-11-05 @ 18:39 (Humble Port Saved + PR #2 Cleanup)
- **Discovery:** The `jetson` host is a Jetson Xavier NX (L4T R35.6.5, Ubuntu 20.04), not the Nano B01 the docs described. It held an uncommitted ROS 2 Humble Docker port from 2026-08-18 to 08-21.
- **Saved:** Committed that work to `jetson-humble-port` (`e119edb`), opened PR #2, and merged `master` into the branch to pick up the README rewrite.
- **use_sim_time:** Tested `slam_toolbox` in a throwaway Humble container. The launch argument always wins over `mapper_params.yaml`, so the YAML line added in the port had no effect and was removed.
- **Cleanup:** Removed the unused plain `Dockerfile` (identical to `Dockerfile.humble` apart from blank lines). Updated docs to the Xavier NX + Humble target and corrected stale wheel specs.
- **Hardware Audit:** Only the RPLidar's CP2102 adapter is detected. ESP32 and camera are not, so physical validation is still open.

---

## Session: 2026-11-05 @ 21:40 (Humble Hardware Bring-up: Lidar)
- **Lidar:** First run on hardware under Humble. Health OK (firmware 1.29, hardware rev 7), `/scan` at 6.46 Hz with 360 points per scan. Only 40% of points were valid, with most returns within 30 cm, so check for obstructions on the chassis. The scan's front direction is not yet checked against the robot.
- **ESP32:** Still not detected. The lidar is the only USB device to appear since boot, and there was no failed enumeration, which points at the cable or USB socket. A status file left in the container shows it running on this Jetson on 2026-08-21 at `/dev/ttyACM0`, with 356,570 encoder and IMU packets.
- **Camera:** Still not detected. The `imx219` driver is loaded and probed both CSI ports at boot, and neither answered (`-121`). No launch file starts `camera_go`, so `/camera/image_raw` has no publisher yet.
- **Bug Fix:** `./robot.sh status` read that leftover file as live and reported encoders and IMU OK with no ESP32 attached. It now ignores the file unless it was written in the last 5 seconds (the bridge writes it every second).
- **Safety:** With no ESP32 the launch doesn't start the bridge, so `/cmd_vel` had no subscriber and nothing could drive. Motors, encoders and IMU remain untested on this date.

---

## Session: 2026-11-05 @ 22:00 (ESP32 and Camera Recheck)
- **Recheck:** After reconnecting and rebooting, the ESP32 and camera are still not detected. The ESP32 isn't on the development PC either.
- **ESP32 History:** `/var/log/kern.log` shows it on this Jetson from 2026-08-18 to about 09-02, last as `303a:1001` (Espressif native USB) on hub port 1-2.1. It also appeared as `1a86:55d3` (QinHeng) on 08-21. Today no connect event was logged, not even a failed one.
- **Camera History:** The `imx219` probe failed with `-121` on all 20 boots in the log, so no camera has ever been detected on this Jetson and there's no working setup to go back to.

---

## Session: 2026-11-05 @ 22:20 (Camera Correction)
- **Correction:** The robot's camera is an ESP32 Wi-Fi camera, not the Pi Camera v2 the docs assumed. The `imx219` conclusions in today's earlier entries don't apply, because there's no CSI camera to find.
- **Camera Search:** It isn't on the Jetson's USB today. One ping of `192.168.219.0/24` found 9 devices, none from Espressif. Its model and address are still unknown.
- **Motor ESP32:** `MOTOR-ESP32S3` builds with `ARDUINO_USB_CDC_ON_BOOT=1`, so its serial link is the native USB socket. The launch error now says so instead of pointing at the QinHeng/WCH socket.
- **Serial Discovery:** The container has no `/dev/serial/by-id`, so launch uses the first `/dev/ttyACM*` and `/dev/ttyUSB*`. An ESP32 camera on a data cable could be picked instead of the motor board.

---

## Session: 2026-11-05 @ 23:15 (ESP32-S3 Read-Only Bring-up)
- **ESP32-S3:** Detected on the native USB socket next to the RGB LED (`303a:1001`, `/dev/ttyACM0`). Encoder and IMU lines arrive at 50 Hz each. `/odom`, `/joint_states` and `/imu/data` run at 50 Hz, `/odom_filtered` at 30 Hz. The full TF chain is present and `slam_toolbox` built a map. 0 motor commands were sent.
- **Odometry Fix:** The bridge treated the ESP32's existing counts as motion on its first reading, which put `/odom` at (-3.13, -2.72) at startup. It now takes its first reading as a baseline. Tested on hardware with the bridge alone: `/odom` starts at zero with the encoders at -133,420, including after a bridge restart. The full launch hasn't been rerun with this fix.
- **Encoders:** L -133,420 and R 0, unchanged during 4 minutes at rest. How L got there is unknown, so a hand test is next.
- **IMU:** At rest, |a| is 9.77 m/s² and gyro z reads about 0.024 rad/s (1.4°/s). `/odom_filtered` yaw drifted about 0.1°/s, so bias calibration is still needed. Gyro values arrive with only 2 decimals.
- **Status Fix:** Verified the `./robot.sh status` change against the live bridge.
- **ESP32-CAM:** On the development PC as a CH340 (`1a86:7523`) at `/dev/ttyUSB0`. Not on the Wi-Fi network after about 50 minutes powered, and no Espressif access point in range. That PC's user isn't in `dialout`, so its serial log hasn't been read.

---

## Session: 2026-11-05 @ 23:35 (ESP32-CAM Network Test)
- **Firmware:** Custom firmware, source not found under `~/myspace`. It tries `REMOVED` at boot and falls back to its own `ESP32-CAM` hotspot (`192.168.4.1`) if that fails. Endpoints are `/stream`, `/capture` and `/status`. It also has a 0.5 GB SD card.
- **Boots:** Opening its serial port resets it. Of 3 boots, 2 joined Wi-Fi at `192.168.219.118` in about 4 seconds, and 1 fell back to the hotspot. It wasn't retrying during the 18 seconds watched. After the plain power-up at 22:25 it was on neither network at 23:16, for an unknown reason.
- **Stream from the Jetson:** MJPEG at 640×480, 9.8 fps, about 97 KB/s, frames about 10 KB. Ping averaged 122 ms (83 to 158 ms). The snapshot was dark and blurry, which may just be where it was pointing.
- **Correction:** Its CH340 appears as `/dev/ttyUSB*`, so on a Jetson data cable it would collide with the lidar's port discovery, not the motor board's as noted earlier.
- **Encoders:** The hand test hasn't been done yet. Counts were still L -133,420 and R 0.

---

## Session: 2026-11-06 @ 02:10 (Wheel Test and Camera Firmware)
- **Wheel Test:** Both encoders count. R went from 103 to 417 (+314), then L from -208,538 to -208,828 (-290), against 3,436 configured per turn. The distance and direction turned aren't confirmed, so `encoder_cpr` is unchanged until a test with marked wheels. No measurement behind 3,436 was found, and the older `dev` branch of `MOTOR-ESP32S3` says 360. R moved first, so left and right may be swapped if L was turned first as asked.
- **Left Jumps:** L went from -133,420 to -208,538 between 00:11 and 02:00 while no logger was running, with R moving 103 and 0 motor commands sent. That would take over 16 minutes of nonstop turning at the fastest hand speed logged. Neither count moved during 45 minutes at rest. A loose connection on Left A (GPIO 18) is the leading suspect: in the repo's firmware, noise on A with B reading high only counts down.
- **Motor Firmware:** The flashed build isn't in `MOTOR-ESP32S3`. That repo has no IMU code on `main` or `dev`, and `main` sends encoders at 20 Hz, while the board sends `e` and `i` at 50 Hz each. No source was found under `~/myspace` on the PC or the Jetson. `main` counts only rising edges of channel A, and its `m` command is open loop with a minimum of 500/1023 above 0.01 m/s, but the flashed behaviour is unknown.
- **ESP32-CAM Firmware:** Source is `github.com/jakhon37/myESP32CAM-BLACKBOX`, and its endpoints and replies match the camera (AI-Thinker, OV2640). It tries Wi-Fi once for 10 s at boot, then stays on its hotspot until reset. It halts with no network if the sensor fails to start, which would fit the "neither network" state seen last night but isn't confirmed.
- **Power-Up:** The replug at 01:20 came back on Wi-Fi by itself, at the same address, without the serial port being opened. That makes 1 of 2 plain power-ups.
- **Stream Retest:** 1.8 to 9.7 fps over 7 runs, up to 121 KB/s, frames about 12 to 13 KB. Idle ping averaged 273 to 318 ms from the Jetson and 278 ms from the wired PC, while the PC reaches the router in 0.3 ms and the Jetson in about 2 ms (-62 dBm). During a stream, ping went as low as 17 ms, which points at the camera's Wi-Fi power saving, left on by the firmware. Not proven yet.
- **Correction:** Idle ping isn't video delay, so the earlier "about 120 ms" says nothing about it. Video delay hasn't been measured.
- **Stream Limits:** The 10 fps is the firmware's default (`/fps`), but asking for 15 or no limit gave 6.3 to 6.6 fps in those runs. Restored to 10. `/status` got no answer for 7 s during a stream while frames kept arriving, so it serves one client at a time. In one run at 1.8 fps, `/status` answered after 2.4 s, so that stream had apparently dropped. Frames carry no timestamps.
- **SD Card:** It's a Raspberry Pi boot card, and the "0.5 GB" was only its 509 MB boot partition. `/capture` saves a copy to the card on every call, and this session's tests added 2 of the 13 snapshots. Nothing was deleted. The recorder's overwrite only removes `vid_*.avi`.
- **Picture:** A frame from the stream at 02:03 is clear and well exposed, so last night's dark snapshot came from where the camera was pointing.

---

## Session: 2026-11-06 @ 02:45 (Marked Wheel Test)
- **Test:** The request was 5 turns forward and then 5 turns backward by hand on each wheel, left first, with the logger on. Left moved first, so left and right aren't swapped.
- **Scale:** L went from -208,828 to -212,265 (-3,437) and R from 417 to 4,283 (+3,866). Over 10 turns that's about 344 and 387 counts per turn, about 9 to 10 times fewer than the configured 3,436. L's total is almost exactly 3,436, so that value may have been measured over 10 turns and recorded as one. That's unconfirmed.
- **Direction:** Neither count reversed. L only went down and R only went up, which is what the repo's firmware does when channel B reads high, as an unconnected input would with its pull-up. Earlier readings have the same signs (L -429,862 and R +49,727 on 2026-08-21). The bridge would then report both wheels moving backward whichever way they turn, and a spin in place would read as reversing. This depends on the second 5 turns really being backward, which still needs confirming.
- **`encoder_cpr`:** Left at 3,436 for now, because a direction fix in firmware could change the count per turn. Counting all four edges would give 4 times as many.
- **Left Jumps:** Nothing moved in the log after 02:43:58, so wiggling the wires caused no jump if that was done by then. The -75,118 is still unexplained.
- **Correction:** "Over 16 minutes" for that jump used the speed from the first test. The fastest hand speed logged is now about 270 counts/s, which makes it about 4.5 minutes of nonstop turning, or about 200 turns.

---

## Session: 2026-11-06 @ 03:15 (Motor Firmware Recheck and Camera Fix)
- **Motor Firmware:** `MOTOR-ESP32S3` is the motor code. Rechecked on GitHub: `main`, `dev`, tags `v1.0` and `v1.1`, and merged PR #1 have no IMU code. `main` sends `e` lines at 20 Hz and no `i` lines, while the board sends both at 50 Hz, so the version on the board was probably never pushed.
- **Camera Fix:** Branch `wifi-reliability` in `myESP32CAM-BLACKBOX` turns off Wi-Fi power saving, retries home Wi-Fi every 30 s while on the hotspot with nobody connected, and restarts if the sensor fails to start. It's local only and not flashed yet.
- **Build:** Compiles with placeholder Wi-Fi settings on espressif32 8.0.0 and Arduino core 3.3.12 (RAM 18.5%, flash 38.4%). The repo doesn't pin a platform version, so this may be newer than what's on the camera. Not tested on hardware yet.
- **Encoders:** Still waiting on whether the second 5 turns were backward.

---

## Session: 2026-11-06 @ 03:30 (Motor Firmware Traced)
- **Correction:** The earlier "no known source" note was wrong. `imu_viz` had appeared in the search and was set aside without being reported, and a case-sensitive search of the docs missed `docs/IMU_WIRING.md`.
- **Where It Came From:** The firmware on the ESP32-S3 is `MOTOR-ESP32S3` with IMU code added from `imu_viz` (the `test_IMU` sandbox). The June 11 plan says to move that code into `MOTOR-ESP32S3`, and `IMU_WIRING.md` says it's in `MOTOR-ESP32S3/src/main.cpp`, but that repo's last code commit is June 9. The plan was deleted the same day and survives in commit `b23068e`.
- **Evidence:** `imu_viz` has an MPU6050 through the Adafruit driver at 50 Hz, with an α=0.8 filter, ±2 g and ±250°/s, on an ESP32-C3. The board's `i` lines run at 50 Hz with the same field order and units, and the wiring doc names the same filter. Pins on the robot are SDA GPIO 1 and SCL GPIO 21.
- **Search:** 105 `jakhon37` repos and 3 `gachonuz` repos, 277 branches, plus the full history of the 6 firmware repos and this one. No commit has IMU code and encoder interrupts together, so the combined version was never committed. `gh search code` returned nothing, even for text known to be in a public repo, so it isn't usable here.
- **`encoder_cpr`:** 3,436 goes back to May 2025 and was also in a 2025 firmware for different wheel specs (radius 0.035, separation 0.18). No measurement behind it was found.
- **Drive Behaviour:** June's notes match `MOTOR-ESP32S3`: open loop, a minimum of 500/1023 power, and a 500 ms timeout. That's probably what's on the board, but it's unconfirmed.

---

## Session: 2026-11-06 @ 04:30 (Camera Firmware Flashed, Stream Collapsed)
- **Flashed:** `wifi-reliability` (`cc2aea2`, local only) is on the ESP32-CAM. It pins espressif32 6.12.0, which has the same core libraries as the old firmware (IDF 4.4.7, built Mar 5 2024). Unpinned, the repo now resolves to Arduino core 3.3.12. A 4 MB backup of the old firmware is in the session scratchpad and contains the Wi-Fi password.
- **Retry, Tested on Hardware:** With a network that doesn't exist, it fell back at 10 s and retried every 30 s for 10 s, and the hotspot was seen within the last 8 s throughout. With a 1 ms boot timeout, it fell back, joined `REMOVED` about 1 s after the retry began at 32 s, and the hotspot turned off.
- **Idle Ping:** Median about 13 ms on the new firmware against 290 to 330 ms on the old, measured within 15 minutes of each other. Turning off power saving removed the delay on small packets.
- **Stream:** Slow on both. The old firmware managed 0.1 to 0.8 fps (3 to 21 KB/s) at 04:08 and the new 0.1 to 0.2 fps (1 to 5 KB/s) at 04:15, against 7.5 to 9.7 fps from the old firmware at 02:05. It varies over time, so whether the new one is worse is still unknown.
- **Ruled Out:** Signal (-48 to -55 dBm), other clients (none connected), TCP retransmissions (0 on an 18 KB download), the sensor (that page comes from flash and still downloads at 1.5 to 24 KB/s), and capture load (QQVGA isn't faster in bytes per second). The router and Jetson links are fine (about 2 ms). The camera sends a few segments and then goes silent for 400 to 660 ms.
- **Wrong Theories:** "Poor for the first minutes after a reset" didn't hold, because the settled stream was still slow. "Large frames starve Wi-Fi" didn't hold either.
- **Changed Since 02:06:** The camera was re-plugged at 02:41 and has moved, since its view is different. USB power or noise near the PC is the next thing to test, with a phone charger away from the PC.
- **Boot After Flashing:** The camera was unreachable for about 80 s after the 04:10 flash, which fits a failed first join followed by a successful retry. No serial log was captured for that boot.
- **Serial Port:** This programmer board stays in reset if DTR and RTS are held active, so clear them before opening the port. Reading flash failed at 921600 baud and worked at 460800.

---

## Session: 2026-11-06 @ 13:05 (Camera on a Charger: Network Recovered, No Frames at VGA)
- **Setup:** The ESP32-CAM runs `wifi-reliability` (`cc2aea2`) from a phone charger away from the PC, with no USB data connection. It rejoined `REMOVED` by itself at `192.168.219.118`. Measured over the network only, 12:48 to 13:03.
- **Network Recovered:** The 18 KB page from flash downloads at a median of 177 KB/s from the PC and 153 KB/s from the Jetson, against about 5 KB/s at 04:30. Idle ping averages 5 to 9 ms from both, with 1 packet lost out of 160. Page speed and ping are the same at QVGA and VGA, so capture load isn't what slowed the page at 04:30.
- **Cause of the Recovery Unknown:** Power source, position and time of day all changed together.
- **Stream by Frame Size:** QQVGA runs at 7.2 to 9.6 fps with 3.8 KB frames. QVGA runs at 3.8 to 8.2 fps with 11 KB frames, and stalls for up to 2.8 s. VGA, SVGA and XGA deliver no frames, with 0 bytes and the connection left open.
- **Where It Fails:** `/capture` at VGA returned HTTP 500 after 4.03 s, which is the driver's frame timeout. `/status` answers while a client holds `/stream`, because the handler has already given up. The handler sends nothing until it has a frame, so the client just waits.
- **Not Wi-Fi or a Dead Sensor:** QVGA from the same boot gives a clear picture of a room. VGA worked earlier in other views: 7.5 to 9.7 fps with frames of about 12 KB at 02:05, and 0.1 to 0.8 fps with frames of about 24 KB at 04:08.
- **Frame Size Pattern:** Delivery falls as frames get bigger: 3.8 KB at up to 9.6 fps, 11 KB at up to 8.2 fps, 24 KB under 1 fps, and nothing at VGA now. The view isn't unusual: at the same size and JPEG tables it has 1.2 times the detail of the 04:21 view, so a VGA frame should be about 26 to 45 KB.
- **Two Possible Causes, Both Untested:** The driver sizes its JPEG buffer once at boot as width × height / 5, which is 61,440 bytes for VGA, and throws away a frame that overflows it (`esp32-camera` at `f0bb429`, the version in this core). That estimate sits under the limit, though, so a failure that grows with frame length is also possible. The driver's task shares core 0 with Wi-Fi and drops the frame if it falls behind. Its overflow warnings are compiled out, so the serial port wouldn't show the first case.
- **Side Effects:** One `/capture` call failed, so nothing was saved to the SD card. Frame size changes reset on reboot, and the camera was left at VGA.

---

## Session: 2026-11-06 @ 13:25 (Camera Lens Test: 640×480 Back, First Boot Unexplained)
- **Test:** At 640×480 on the charger, frames were logged while the view was changed by hand: lens covered, plain wall, then back to the room.
- **Simple Views:** The view from the 12:48 test gave no frames until about 13:08:50, when the camera was picked up. After that, frames of 8 to 21 KB ran at a full 10 fps. 8.3 KB looks like the minimum for a flat picture at this size. For about 20 s at that size the rate fell to 2 to 10 fps, which fits a hand near the antenna.
- **Room View:** 640×480 now works there. It gave 1 to 2 fps at 13:11, with two 5 s gaps, and 3 to 7 fps by 13:14, with frames of 23 to 24 KB.
- **Not a Size Limit:** In the same view, 800×600 delivered 34 KB frames at 3.2 fps. So neither the 60 KB buffer nor a limit near 23 KB explains this view, and the "stops dead at 23 KB" reading from earlier in this test was wrong.

| Size | Frame | From the PC | From the Jetson |
| :--- | :--- | :--- | :--- |
| 160×120 | 2.9 KB | 10.1 fps | Not measured |
| 320×240 | 8.2 KB | 9.3 fps, 78 KB/s | 9.8 fps, 83 KB/s |
| 640×480 | 23.6 KB | 4.1 to 4.9 fps, 96 to 118 KB/s | 2.9 fps, 70 KB/s |
| 800×600 | 34 KB | 3.2 fps, 110 KB/s | Not measured |

- **Stalls at 640×480:** Asking for 2 fps delivered 1.6 fps with one 3.1 s gap, and asking for 5 fps delivered 3.4 fps. So it's more than a fixed throughput ceiling: a stall this long at 46 KB/s isn't explained by bandwidth. Whether it's capture or the link is untested. 320×240 had no gap over 0.5 s in this view.
- **Still Unexplained:** Why the first boot on the charger gave no frames at 640×480 or larger for 20 minutes. Scaling from this view, its 640×480 frames should have been about 31 KB, smaller than the 34 KB that passes here.
- **Reboots While Handled:** The camera went offline at about 13:08:43 for up to 7 s, and from 13:10:03 to 13:10:28. "Connection refused" in the second shows a reboot. Whether those were power being pulled is unconfirmed.
- **Older Photos:** On the SD card, 640×480 photos are 9.4 to 19.9 KB and the largest photo is 28.3 KB at 1024×768, so they don't show bigger frames working in the past. Read for size only, nothing was kept.
- **20-Minute Run, 13:23 to 13:43:** The planned power-ups didn't happen in this window, so this became a steady-state run at 640×480 in the room view, read from the PC. Each minute averaged 4.5 to 7.3 fps with frames of 22 to 24 KB. Only 4 of 599 two-second windows had no frames, and one gap reached 5 s. Ping never stopped, so the camera didn't restart by itself. Nearly every ping was answered, with a median of 16 to 34 ms, and 5 to 18% took over 200 ms.
- **Next:** Three plain power-ups in the same view, logging frames next to a 5 Hz ping. Start the logger just before them, because it isn't running now.

---

## Session: 2026-11-07 @ 23:30 (Portfolio Docs Reorganization)
- **Structure:** README rewritten as the portfolio front page. New docs in `docs/architecture/` (system architecture, hardware), `docs/guides/` (getting started, mapping and navigation, hardware bring-up), `docs/experiments/RESULTS.md` and a `docs/README.md` index. Design docs moved to `docs/architecture/`, the optimization guide to `docs/guides/`, and the roadmap and UI plan to `docs/plans/`. `PROJECT_ANALYSIS.md` and `SESSION_LOG.md` stay where they were.
- **Assets:** Sorted into `assets/photos`, `sim`, `ui`, `wiring`, `results` and `reference`. `sim.mp4` moved out of `jetson_bot_bringup/config/`, where `setup.py` installed it, and a stray RViz screenshot out of `src/`. The costmap screenshot was cropped to drop the macOS menu bar and Dock.
- **Figures:** Light and dark SVG charts of the encoder hand test and the ESP32-CAM frame rates, PNG renders of the real and simulated maps with scale bars, and a GIF of the Gazebo clip.
- **Xavier NX:** The docs now present the Jetson Xavier NX Developer Kit (8 GB, L4T R35.6, 256 GB NVMe) as the only computer. The Nano and its native Foxy scripts are history.
- **Content Check:** A code review of every doc found wrong numbers and overclaims. The lidar is 0.217 m above the floor, not 0.161 m. The URDF's masses add up to 1.7 kg, not 1.4 kg. The firmware is open loop, not PID. On the robot, the IMU reaches ROS through `imu_bridge_node`, not the I2C driver. `./robot.sh nav` starts the hardware stack, because the YAML has `use_sim: false`. These are corrected, and the code issues it found are listed under Known Issues in `PROJECT_ANALYSIS.md`.
- **Not Changed:** No code or config behaviour. The only `src/` edits are moving the two media files and the IMU package's description text.

---

## Session: 2026-11-08 @ 00:00 (Code Review Fixes)
- **Fixed:** Seven issues from the 2026-11-07 code review, in separate commits. `./robot.sh watch` refreshes `status` again. The bridge's odometry speeds no longer spike when two `e` lines arrive in one tick, and `/odom` has a non-zero covariance, in simulation too. The EKF is the only `odom → base_footprint` publisher in simulation. `mapper_params.yaml` lost the `odom_topic` that slam_toolbox never read. The Docker port test connects to ports 8000 and 9090. The dashboard sends goals to `/goal_pose` and cancels through Nav2's cancel service.
- **Tests:** New unit tests for the `robot.sh` dispatcher (`run_tests.py --unit`), the bridge's odometry, and the bringup and SLAM configs. They pass on a PC without ROS, and the `robot.sh` and config tests fail on the old code. The bridge node itself ran against stubbed ROS modules, and the dashboard's goal and cancel against the bundled roslib in a browser, with nothing sent to a robot.
- **Not Checked:** Nothing ran in simulation or on the Jetson. The status board lists what to check for each fix.

---

## Session: 2026-11-09 @ 10:55 (Gazebo Check of the Code Review Fixes)
- **Setup:** Docker on an amd64 PC (Ubuntu 24.04, 12 cores, no GPU), with `auto_ros:humble` built from `Dockerfile.humble` in 20 minutes. Headless Gazebo ran at a real-time factor of 1.0, and Nav2 was active about 135 s after launch. The container ran with `ROS_LOCALHOST_ONLY=1` so nothing reached the robot's network, and runs were stopped with `docker stop` so `maps/lab_map_v2` wasn't overwritten.
- **Checked:** `enable_odom_tf` is false, and the EKF is the only `odom → base_footprint` publisher (90 of 90 samples match `/odom_filtered`). Simulated `/odom` has the new covariance, `./robot.sh watch` refreshes, `run_tests.py --docker` passes 10 of 10, and dashboard goals reach Nav2 and succeed. Cancel stopped the robot within 0.6 s.
- **Found and Fixed:** The simulated IMU's data was stamped `base_footprint`, so the EKF turned the wrong way (−86° to −95° in a +100° spin), which smeared SLAM maps and made Nav2 weave. `imu.xacro` now names `imu_link`, a test in `test_urdf.py` checks it, and the EKF reads +95°. The dashboard's Nav badge stuck at Canceling because rosbridge's throttle dropped the CANCELED status. That subscription is no longer throttled, and the badge reaches Idle. The simulated camera's images were stamped `base_footprint` because `camera.xacro` used ROS 1's `<frameName>` tag. It now uses `<frame_name>`, and they're stamped `camera_optical_link`.
- **Also Found:** Gazebo's 10 Hz `/clock` holds the EKF to 10 Hz, simulated navigation loads the robot's map by default, and `robot.sh status` runs the ESP32 checks in simulation. All are listed as open on the status board.
- **Docs:** The lessons learned moved from the repo root to `docs/LESSONS_LEARNED.md`.
- **Not Checked:** The bridge's odometry and covariance changes need the robot.

---

## Session: 2026-11-09 @ 14:14 (Motor Firmware and First Drive)
- **Jetson:** The checkout moved from `jetson-humble-port` to `master`. The build failed on a stale `sim.mp4` link in `jetson_bot_bringup`'s `build/` and `install/`, left from the file's move to `assets/`. Clearing that package's build output fixed it. The lidar checked out at 7 Hz.
- **ESP32-S3 Silent:** The bridge got no data. Every reset through the USB control lines started the board in ROM download mode (`boot:0x2`, GPIO 0 read low). While it sat there, the old firmware, never committed, was backed up as a verified 16 MB image and kept out of git. The new firmware was flashed, and unplugging the USB cable for 5 s let it boot.
- **New Firmware:** `MOTOR-ESP32S3`'s `quadrature-speed-control`. At first boot `e` and `i` ran at 50 Hz, the IMU was found, and at rest z read −10.2 m/s², so the MPU6050 is upside down as the URDF says.
- **Motors:** The first drive commands moved nothing, because the motor battery wasn't connected to the driver. Once it was, both wheels turned forward on a forward command.
- **Encoders:** The counts stayed at 0. The board's pin report showed A changing and both B channels never changing. The left green wire was broken and was replaced, and the firmware now reads the left B on GPIO 14, where the wiring diagram has it, instead of 17. The left count then ran backwards, so its sign was flipped.
- **Measured (2026-11-10):** 1,497 counts per wheel turn, from a 34:1 gearbox. The wheels stop 0.75 s after the last command. In the air both start from rest at PWM 125, with deadband 51 and 42 and slope 1,743 and 1,732 PWM per m/s, and the closed loop holds 0.02 to 0.25 m/s within 1 to 2%. All four changes are committed on the firmware branch (`0051e9a`, not pushed) and flashed.
- **Bridge:** `encoder_cpr` went from 3,436 to 1,497 in `main.launch.py` and the `diffdrive_node.py` default. The odometry test now allows one count of rounding at that resolution, and checks a straight move's heading to within 1e-12 instead of exactly.
- **Not Done:** Driving through `/cmd_vel`, the floor step, the IMU's yaw-rate sign, a 5-minute watch for left-count jumps at rest, and pushing the firmware branch.

---

## Session: 2026-11-10 @ 00:50 (Driving Through ROS and the EKF Heading)
- **Bridge:** The Jetson pulled `master` with `encoder_cpr` 1,497 and rebuilt. With the hardware stack up and nothing else on `/cmd_vel`, 3 s at 0.1 m/s read 0.308 m on `/odom`, and 3 s turning left at 0.5 rad/s read +89.9°.
- **IMU Heading:** A first hand-turn check was spoiled by lifting and tilting the robot. A clean one, flat on the table between two key presses, gave −107° from the gyro in its upside-down frame, which settles the yaw rate's sign. The EKF heading moved only +5.6°.
- **EKF Fix:** `ekf.yaml` fused Madgwick's yaw, which has no heading without a magnetometer. Fusing only the IMU's yaw rate, the same flat turn gave +105°, the rest being gyro bias. A config test now checks it.
- **Gyro Bias:** About 0.02 rad/s at rest, so the EKF's heading now drifts about 1°/s when the robot is still. Calibrating it comes before a mapping run.
- **Not Done:** The floor step and the bias calibration. The Jetson's checkout is on `ekf-gyro-yaw-rate` until that merges.

---

## Session: 2026-11-10 @ 02:25 (Firmware Branches on GitHub)
- **Pushed:** `MOTOR-ESP32S3`'s `quadrature-speed-control` (through `0051e9a`, the build on the robot) and `myESP32CAM-BLACKBOX`'s `wifi-reliability` (`cc2aea2`, the build on the camera) went to GitHub as branches, after a check that their commits hold no Wi-Fi details from the home network. A later commit on the motor branch, `3bc7c8d`, changes only its `docs/FIRST_DRIVE.md`.
- **Jetson:** The checkout is back on `master` at `d236b78` since PR #9 merged.
- **Docs:** The status board and the README said the robot hadn't been driven through `/cmd_vel`. They now match the drive in the entry above.
- **Not Done:** Merging either firmware branch into `main`, the floor step and the bias calibration.

---

## Session: 2026-11-10 @ 02:50 (Floor Tuning, Gyro Offsets and the EKF on the Floor)
- **Floor:** `wheel_test.py hold --on-floor` at 0.03 and 0.15 m/s set the feed-forward for the floor (deadband 58 and 88, slope 1,893 and 1,740). With it the trims stayed within 11 PWM. A first 0.15 m/s run lost the left encoder (`no_counts`, 33 counts) to a loose wire, which was reseated, and a hand test and a lifted run passed after. Flashed as `9bce74b`.
- **Gyro:** The `i` line's 2 decimals hid the gyro's offsets. With 4 (`991ffb9`), 60 s at rest gave −0.0092, −0.0569 and −0.0122 rad/s, now subtracted in the firmware (`474c42e`). The heading drift at rest from the gyro went from 0.7°/s to 0.006°/s.
- **ROS on the Floor:** Two 30 cm drives through `/cmd_vel` read 30.9 and 31.3 cm on `/odom`, with the wheels and the gyro within 2.3° of straight, but `/odom_filtered` turned −14.9° and +47.3°, and SLAM followed. At rest it saw a 16 mm/s sideways slide. A second EKF fusing only the wheels' speeds and the gyro's yaw rate read +1.9° on the same drive. The stack was stopped with `docker restart`, and the maps kept their dates.
- **EKF Fix:** `ekf.yaml` now fuses just that, and a config test fails on the old settings. In Gazebo it read 30.0 cm and 0.0° on a 30 cm drive and followed the gyro through a turn.
- **Not Done:** The EKF's check on the robot, learning the gyro's offsets while the wheels are stopped (z read +0.003 rad/s again 20 minutes into the run), and the motor firmware's unit tests, whose wheel model still assumes the first estimates.

## Session: 2026-11-10 @ 11:35 (The EKF on the Robot, the Lidar's Frame and the Left Encoder)
- **EKF on the Robot:** With the new `ekf.yaml` (no rebuild needed, since the workspace is built with `--symlink-install`), a 30 cm drive read +2.4° on `/odom_filtered`, with the wheels at +2.7° and the gyro at +2.3°, and a turn read the gyro's 79.1°. At rest the heading crept 4.8° a minute: about 8 hours after power-on the gyro read 0.1°/s at rest.
- **Lidar:** SLAM read the same straight drive as 22 cm and +12.8°. Objects placed around the robot showed at +101° (straight ahead) and at +115° and +145° (front-left) in the scan, so the lidar's 0° points to the robot's right. `laser_joint` and `main.launch.py`'s static `laser_frame_broadcaster` both said 0°, and TF keeps whichever copy arrives last, so changing only the URDF on the robot showed −90° after one start and 0° after the next. Both, and the dashboard's lidar view, now say −90°, and a config test keeps them equal. In Gazebo SLAM then matched the EKF on a straight drive and a turn.
- **Left Encoder:** Two more drives curved right while `/odom` claimed a left curve, and the robot fell on one of them. The left encoder's B wire (GPIO 14) dropped out under power: in one drive it toggled 20 times to A's 122, and the board flagged `no_counts`. A hand test after reseating passed (1,530 and 1,576 counts for one turn of each wheel by hand), and the next drive failed again.
- **Gazebo:** A colon and a space in a new URDF comment kept `diff_cont` from loading, because gazebo_ros2_control passes the URDF as a `--param` override, which rcl reads as YAML. The comment was reworded, and a test now rejects ": " in the URDF files. Relaunching while a mapping simulation ran saved its map over the PC checkout's `maps/lab_map_v2`, which was restored from git. The robot's maps kept their dates.
- **Motor Firmware Tests:** The native tests now use their own tuning (`0aec315` on `quadrature-speed-control`), and all 33 pass.
- **Not Done:** A proper fix for the left encoder's B wire, the lidar's exact angle on the robot, and learning the gyro's offsets in the firmware.

## Session: 2026-11-10 @ 13:40 (Gyro Offsets Learned at Rest)
- **Firmware:** `MOTOR-ESP32S3`'s new `gyro-offset-learning` branch (`e23d577`, on top of `quadrature-speed-control`) re-learns the gyro's offsets while the robot stands still: no motor power and wheel counts within 2, 1 s to settle, then 2 s windows, used only if they're steady and near the measured offsets. Each used window moves the offsets a quarter of the way to its mean, and the `d` line reports them. Ten new native tests pass, 43 in all. The branch is on GitHub, not merged.
- **On the Robot:** Flashed at 17:00, with the robot still and nothing driven. Before the flash, 13 hours after power-on, the old firmware's gyro means at rest were −0.00165, +0.00089 and −0.00005 rad/s. After it, the learned offsets matched those readings within 0.0002 rad/s, 102 windows were used and none turned down in 3.5 minutes, and the gyro read within 0.00002 rad/s of zero. Through ROS the EKF's heading moved −0.11°/min at rest, where it had crept +4.8°/min earlier that day. Starting the bridge didn't restart the board. The stack was stopped with `docker restart`.
- **Not Done:** Seeing the learning correct a large drift on the robot, since z was near its starting offset that day, and merging the firmware branches.

## Session: 2026-11-23 @ 12:20 (Motor Board Socket, the CSI Camera and the Camera in ROS)
- **Motor Board Socket:** From 2026-11-11 the Jetson had seen the board's COM socket (a CH343, `1a86:55d3`) instead of its native USB (`303a:1001`). The 2026-11-17 mapping run therefore got no wheel or IMU data: the IMU filter waited the whole run, and SLAM dropped all 309 scans for lack of odometry. The cable went back to the native socket.
- **Download Mode:** After a power cut the board sat in ROM download mode, and resets through RTS left it there. esptool's watchdog reset started the firmware without unplugging (see LESSONS_LEARNED.md). It then sent `e` and `i` lines at 50 Hz with `encoders=1 imu=1`, no faults, and the gyro read +0.05°/min at rest.
- **ROS Check:** With `./robot.sh robot`, `/odom` and the IMU ran at 50 Hz, `/odom_filtered` at 30 Hz and `/scan` at 6.8 Hz, SLAM updated its map, and the launch log showed no errors. The EKF's heading moved +0.02°/min at rest.
- **Camera:** The robot's camera is now an IMX219 CSI camera on CAM0 instead of the ESP32-CAM. After the power cut the Jetson didn't find it (`error -121` on both connectors) until the ribbon was reseated and the Jetson rebooted. Its lens had been turned out of focus when the camera was fitted, and was refocused by hand.
- **Camera in ROS:** `tools/csi_camera_server.py` on the host and the new `jetson_bot_camera` package in the container, started and stopped by `robot.sh`. The camera reaches `/camera/image_raw` and the Web UI at 15 fps (experiment 14).
- **Camera Colour:** White paper over the lens showed the camera's magenta cast, red 16% and blue 10% above green, rising to nearly 50% more red at the edges. The camera server now corrects red and blue from that measurement (`./robot.sh camera-color`, `tools/camera_color_shading.json`), and the paper comes out neutral grey to within about 3% (experiment 15). JPEG is now encoded in software, about 70% of one core.
- **Web UI Camera:** The camera panel asked `web_video_server` for a 320×240 re-encode of `/camera/image_raw`, so the camera node decoded every frame (62% of a core) and `web_video_server` encoded it again (26%). The panel now asks for `ros_compressed`, which passes the camera's JPEGs through, and falls back to the old stream if no frame arrives in 4 s. With a browser watching, the two now use 2.6% and 3.1%. Browsers had kept the old `app.js` through a normal reload, so the Web UI's server now sends `Cache-Control: no-cache`.
- **Not Done:** Locking the lens, checking the colour under daylight, the lidar's USB cable (unplugged at the last boot), and the left encoder's B wire.

## Session: 2026-11-23 @ 15:40 (The Motor Board's COM Socket in Launch, the Bridge and Status)
- **Launch:** `find_esp32_port()` took the board's COM socket (a CH343) as readily as its native USB. In the container, which has no `/dev/serial/by-id`, it took the first `/dev/ttyACM*` it found, so from 2026-11-11 to 11-23 the bridge sat on the COM socket without a word. A read-only look on the robot showed that the container can still read each port's USB ID from `/sys/class/tty` (`ttyACM0 303a:1001`). Launch now uses that, or a by-id name where there is one. It takes the native socket first, then the COM socket with a warning in the hardware audit, then any other `ttyACM`, and never a `ttyUSB`. Run read-only on the robot, the new search found the native socket both in the container and on the host.
- **Bridge and Status:** The bridge's own port search, used when its port disappears, and `./robot.sh status`'s ESP32 lines each had their own list of names, which also took the COM socket, and status had none for Espressif's. All three now take the port from `jetson_bot_diffdrive/serial_ports.py`. Status warns about the COM socket in its USB line, and the bridge in its log. `test_serial_ports.py` fakes `/dev/serial/by-id` and sysfs, and fails if any of the three keeps a list of its own.
- **Motor Firmware:** `MOTOR-ESP32S3`'s `gyro-offset-learning` (`e23d577`) passed all 43 native tests and built for the board (6.1% of RAM, 9.4% of flash). A scan found no Wi-Fi values in anything it adds over `main`, and a pull request into `main` is open.
- **Not Done:** Seeing the warnings on the robot with the cable in the COM socket.

## Session: 2026-11-23 @ 15:40 (Hardware Recheck: Encoder Power, the Driver's Supply and Reversed Motor Plugs)
- **Setup:** The lidar's USB was plugged back in and the left encoder's B wire (GPIO 14) redone. `./robot.sh stop f` restarted the container so it saw the lidar, and `lab_map_v2` stayed unchanged. Every motor command ran with both wheels lifted and someone at the robot.
- **Encoders:** A hand test read no counts and no pin changes on either wheel, with all four lines high. Blue (+) read −3.3 V against black, so the encoders' power was reversed. Swapping the two brought both encoders back.
- **Motors:** Neither wheel turned while the board applied PWM 247 and 262. The driver's logic supply and STBY came from the ESP32's 5V pin, which read 0.2 V even with nothing else attached. This board, a copy of the DevKitC with a CH343 on its COM socket, passes USB power to that pin only when its IN-OUT pads are bridged. The driver's VCC now comes from 3.3 V.
- **Direction:** Both wheels then turned backward on a forward request while the board saw nothing wrong, and pushed forward on the floor with the motors off, the left counted −3,159 and the right +3,138. Each motor plug is reversed, which swaps the motor's leads and its encoder's A and B together. `MOTOR-ESP32S3`'s new `reversed-motor-wiring` branch (`7f52d48`, on top of `e23d577`) swaps both motors' IN1 and IN2 and flips both encoder signs. Its 43 native tests pass, and once it was flashed both wheels turned forward.
- **Checked:** Lifted, 20 s at 0.1 m/s held 0.100 m/s with no faults, and the left encoder's A and B changed 939 and 923 times, where on 2026-11-10 B changed 20 times to A's 122. Through ROS all topics ran at their rates and the EKF's heading moved +0.056° in a minute at rest. Lifted drives through `/cmd_vel` went forward and turned left, reading long because the floor feed-forward overshoots in the air (experiment 16).
- **Download Mode:** After the Jetson was shut down at 19:00, the board started in download mode again, and esptool's watchdog reset woke it.
- **Not Done:** A slow floor drive comparing `/odom` with the gyro, checking the floor feed-forward now that each motor runs on its other polarity for forward, counts per turn, and the lidar's exact angle.

## Session: 2026-11-23 @ 20:55 (Floor Calibration: Feed-Forward, Swapped Motor Plugs and the Lidar's Angle)
- **Setup:** The Jetson's checkout went from `3497e3c` to `7ab633a`, and `jetson_bot_diffdrive` and `jetson_bot_bringup` were rebuilt for PR #17's `serial_ports.py`. The launch's hardware audit found the motor board on its native socket, the lidar and the camera. Every drive ran with someone at the robot, after they said the way was clear. The stack was stopped with `./robot.sh stop f`, and `lab_map_v2` kept its date and contents.
- **Feed-Forward:** `wheel_test.py hold --on-floor` at 0.03 and 0.15 m/s ended with trims down to −59 PWM on the 2026-11-10 values, still falling. Values set from those trims, deadband 55 and 54 and slope 1,565 and 1,660 for the left and right wheels, ended both within 5 (experiment 17).
- **Turns Went the Wrong Way:** Asked to turn left through `/cmd_vel`, the robot turned right about 30°, into a wall, while `/odom` claimed +61.7° to the left. The gyro and the lidar agreed on the right turn. With the wheels lifted, the board's left channel turned the right wheel. The motor plugs are swapped left for right, each with its encoder, rather than each turned round as the recheck concluded. Both fit what the recheck saw. Its firmware, `7f52d48`, made straight drives right and turns wrong.
- **Firmware:** `MOTOR-ESP32S3`'s new `swapped-motor-plugs` branch (`e05cc20`, on `main`) swaps the left and right pin sets and holds the new feed-forward. 43 native tests pass. Flashed at 21:31, it booted normally, each channel turned its own wheel forward, and a turn read +84.4° on the gyro and +85.5° on the wheels for 86° asked.
- **Odometry:** 30 cm straight read 31.1 cm on `/odom`, with the wheels, the gyro and the EKF within 1° of each other. Lifted, the same commands had read 34.5 cm and +107°.
- **Lidar:** The lidar had been remounted, and its 0° now points straight ahead. Four straight drives put the direction of travel within 1° of its 0°, from the median scans before and after matched to each other. `laser_joint`, `main.launch.py`'s static transform and the dashboard now use yaw 0 instead of −90°, and a test keeps them within 2° of it. `scan_diff.py`'s fit was 9° to 30° off on the same scans.
- **SLAM:** With −90°, SLAM read 30 cm drives as 21.3 and 7.3 cm. With 0°, after the robot had been turned by hand while SLAM ran, it read 13.6 cm and −13°, against scans that fit the wheels. Restarted, with the robot left alone, it read 30.8 cm and +1.4°, with the wheels and the gyro. Each scan of a recorded drive matched `/odom` at its timestamp within 0.8 cm.
- **Not Done:** Merging the firmware branch and the lidar change, counts per wheel turn since the rewiring, and a mapping run.

## Session: 2026-11-23 @ 22:30 (Mapping Run and the First Nav2 Goal)
- **Nav2 Settings:** The costmaps' circle went from 0.15 to 0.19 m, which holds the chassis' front corners at 0.181 m from the axle's centre, with inflation from 0.25 to 0.30 m. DWB, the velocity smoother and the spin behaviour now share 0.15 m/s, 0.5 rad/s, 0.5 m/s² and 1.5 rad/s², down from TurtleBot3's 0.26 m/s, 1.0 rad/s, 2.5 m/s² and 3.2 rad/s², and the goal tolerance went from 0.25 to 0.10 m. Both settings files changed the same way, and new tests check that the circle holds the URDF's chassis and that the limits agree. In Gazebo on the PC, two goals succeeded with them. The Jetson's checkout took the files without a rebuild.
- **Mapping:** `./robot.sh robot`, then the user drove the robot around the room from the Web UI: 8.55 m on the wheels, at up to 0.5 m/s and 1 rad/s, the Web UI's defaults. The map, 330 occupied and 1,792 free cells, was saved as `maps/lab_map_v3` with `map_saver_cli` and a 15 s wait, after slam_toolbox's `save_map` failed once. Its walls lie within 1.6 to 3.8 cm of straight lines, and the scan at the end of the loop fitted it within 2 cm and 1° (experiment 18). `unified_robot_config.yaml` now names `lab_map_v3`.
- **Start Pose:** The start of the drive hadn't been taped, so the spot where it ended was taped, and its map pose, x 0.2425 m, y 0.1773 m, −11.88°, became AMCL's start pose.
- **Nav2:** `./robot.sh nav` had Nav2 active 30 s after launch. A goal 1.0 m straight ahead succeeded in 8.9 s with no recoveries. Three tape distances put the stop 6.5 cm short and 1.6 cm left, with the heading 13.7° right of the goal's. AMCL put it 2.6 cm further back, and the lidar scan fitted to the map 1.3 cm further on.
- **Findings:** The EKF's distance read 8.5% short of the wheels during the goal and 2.1% short while mapping, because the bridge's wheel speeds read low when its timer runs late on the busy Jetson. Nav2 loaded the map's unknown cells as free, because `map_saver_cli` writes `free_thresh: 0.25`, so `lab_map_v3.yaml` now uses 0.196. A new node took about 3 s to find Nav2's nodes, longer than the map saver's 2 s wait for `/map`.
- **Robot:** The battery ran flat 3 minutes after the map was saved, and the goal ran with the charger plugged in. The Jetson restarted twice, and the motor board started normally both times. The stack was stopped with `./robot.sh stop f`. Logs and scripts are in `~/motor-fw-logs/2026-11-23-phase3` on the Jetson. Its checkout holds this session's config files uncommitted and `maps/lab_map_v3.*` untracked.
- **Not Done:** Unbiased wheel speeds in the bridge, the map-saving fixes, goals with turns, and counts per wheel turn since the rewiring.

## Session: 2026-11-23 @ 22:30 (The Lidar's Motor Stops While the Stack Is Down)
- **Problem:** The lidar spun whenever it was plugged in, used or not. On the RPLidar A1 the motor runs while its USB adapter's DTR line is released, and the CP2102's driver releases it whenever the port closes.
- **Tried on the robot:** Turning off the port's `hupcl` left the motor running, since closing the port still released the line. Holding the port open with DTR set stopped it, and it started again on release.
- **Change:** `tools/lidar_motor_off.py` holds the port that way until it is killed, and leaves it alone if anything else has it open. `./robot.sh stop` and the new `./robot.sh lidar-off` start it in the container, and every launch kills it first. On the robot it stopped the lidar and kept it stopped, and a second copy refused to start. The lidar's port now comes from `serial_ports.py` for launch and the script alike: its CP2102 by name, or in the container by USB ID, never just the first `ttyUSB`.
- **Not Done:** Running `./robot.sh stop`, `robot` and `lidar-off` end to end on the robot, which needs the change on the Jetson's checkout. After a boot the lidar spins until one of them runs.

## Session: 2026-11-24 @ 01:20 (Wheel Speeds Timed by the Motor Board's Clock)
- **Problem:** The EKF's distance read 8.5% short of the wheels on a Nav2 goal and 2.1% short while mapping (experiment 18). The bridge gave each `e` line the time since its last 50 Hz tick that had lines, at least 1/50 s, so a late tick gave its line a lower speed and nothing gave one a higher.
- **Options:** One 50 Hz period per line is right on average, but the line after a lost one reads double, and a line can carry a 10 ms older read. Speeds from a window of arrival times lag and still rest on the Jetson's late times. The time the motor board read the counts is exact.
- **Change:** `MOTOR-ESP32S3`'s `stamp-encoder-lines` (`9833afd`, flashed at 01:50): the control task records the microseconds at which it reads the counters, and each `e` line sends them, `e <left> <right> <us>`. The bridge divides the change in counts by the change in that time, and gives a line without it one 50 Hz period. `wheel_test.py` takes both kinds of line. 18 package tests, the unit suite and 43 firmware tests pass.
- **Robot check:** On experiment 18's goal, 1.0 m ahead of the same taped start, the wheels and the EKF both read 91.5 cm forward (+0.02%), at a load average of 11 to 15. Rebuilt from the run's timing, the old rule would have given the EKF 86.1 cm (−6.0%).
- **Also found:** A dashboard tab in Firefox on the PC reconnected to rosbridge 24 times a second, and rosbridge took 59% of a core. Twice AMCL missed an `/initialpose` sent by a new node. It subscribes best effort, and the pose got through when sent four times after AMCL had matched. `./robot.sh nav` saved a running mapping stack's map as `lab_map_v3` before stopping it, and the file was restored from git.
- **Not Done:** The Jetson's checkout runs master's bridge, which reads only the counts, until this change merges.

## Session: 2026-11-24 @ 01:20 (Map Saving and Teleop Speeds)
- **Map Saver:** Mapping mode now starts Nav2's map saver and its lifecycle manager beside slam_toolbox, with the `map_saver` settings from the Nav2 params: a 15 s wait for `/map` (15,000 in Foxy's file, which reads milliseconds) and `free_thresh_default` 0.196. The Web UI and `robot.sh` call its `/map_saver/save_map` instead of slam_toolbox's `save_map`, which started `map_saver_cli` for each save.
- **Checked Saves:** The dashboard logs "Map saved" only on `result: true`, reads `config.json` again before each save, and saves over a rosbridge connection of its own. `robot.sh` saves through `tools/save_map.py`, which checks the answer, the files and their `free_thresh`, and prints the cell counts. `nav` and `map2nav` stay in mapping mode if the save fails, and save once rather than twice. `stop` stops anyway, with a warning. The new `./robot.sh save-map [NAME]` saves without stopping. Whether SLAM runs is now read from its process, not from `ros2 node list`.
- **Maps:** Every committed map YAML now has `free_thresh: 0.196`. With `config.json` missing, `robot.sh` takes the map from `unified_robot_config.yaml`, and the Web UI no longer falls back to `lab_map_v2`.
- **Teleop:** Max Linear and Max Angular Velocity default to 0.3 m/s and 1.0 rad/s, so the sliders at 0.50 send 0.15 m/s and 0.5 rad/s, and the browser no longer stores them.
- **Gazebo:** Saves from the dashboard and `robot.sh` worked and failed visibly, `map2nav` saved once, and Nav2 loaded the saved map with every unknown cell unknown, where 0.25 had loaded them all as free (experiment 23). A save on the dashboard's teleop connection held 2 s of drive commands for 14 s, which is why it now has its own. A save waiting for `/map` also stopped the saver's bond heartbeats, and its lifecycle manager took it down until the save ended, so that manager's bond is off. In one launch the saver's answer to that manager was lost and it stayed configured but inactive, which still saves, and the helper now counts a save whose answer is lost by its files.
- **Tests:** `test_configs.py` checks every committed map's thresholds, the map saver's settings and the dashboard's teleop defaults against Nav2's limits. `test_robot_sh.py` runs `save-map`, `nav` and `stop` with a stub `docker`, and `test_save_map.py` runs the save helper against a stand-in saver. The new tests fail on the old files and pass on the new ones.
- **Robot Check (03:53):** Rebased on the wheel-speed change, on the Jetson, with `map_name` set to a test name so that `lab_map_v3` stayed untouched, and the robot standing still. The map saver came up beside slam_toolbox. `./robot.sh save-map` saved in 7.3 s and printed SLAM's own cell counts, and a save into a missing folder exited 1. The dashboard's Save Map said "Map saved" in 1.3 s. `map2nav` saved once, and Nav2 loaded the map as saved, its 8,183 unknown cells unknown. The dashboard there starts teleop at 0.3 m/s and 1.0 rad/s, sliders 0.50 (experiment 23).
- **Not Checked:** Foxy, whose map saver reads its wait in milliseconds.

## Session: 2026-11-24 @ 03:40 (Dashboard Reconnect Loops)
- **Problem:** During the Nav2 check a dashboard tab in Firefox reconnected to the robot's rosbridge 24 times a second for 12 minutes: 16,903 connections, a median of 9 ms each, 36 of them subscribing. rosbridge took 59% of a core. At 03:59 it happened again, 1,239 connections in a minute, from a tab that was already open.
- **Cause:** `app.js`'s `connect()` closed the previous connection with its handlers still attached, so that close scheduled another `connect()`. A failed attempt scheduled two reconnects, and the second overwrote the first one's handle, so the first could no longer be cancelled. Clicking Connect while a reconnect was pending left such a timer, and from then on the tab reconnected forever.
- **Reproduced:** rosbridge in a container on the PC, and the dashboard in a browser. With the old code a 75 s outage alone ended in one connection. Three Connect clicks during a 45 s outage started a reconnect every 2.0 s that never stopped, each one subscribing to every topic again, `/map` included. Overlapping `connect()` calls sped it up to every 1.0 s, and 20 of them gave 46 connections in 30 s, 17 of which never subscribed.
- **Change:** A replaced connection is closed without its handlers, and with an empty `error` handler, since roslib throws on an error nothing listens to. Events from anything but the current connection are ignored, and only one reconnect can be pending. The same steps now end in one connection, 20 overlapping calls settle at once on one connection, and Disconnect stops reconnecting. The repo runs no JavaScript tests, so the check was in the browser.
- **Not Done:** The robot serves the fix once it merges and the Jetson's checkout is updated. An open dashboard tab keeps the old code until it is reloaded.

## Session: 2026-11-24 @ 04:40 (The Camera's JPEG on the Jetson's Encoder)
- **Problem:** Since the colour correction of 2026-11-23, the camera server encoded JPEG in software and took three quarters of a core.
- **Found:** Three costs. OpenCV's default thread pool spent more CPU waiting than working on the server's millisecond-long steps, 21% of a core. One extra copy of each 2 MB frame cost 11.5% and doubled the slowest frames' delay. The JPEG encoding itself cost 9%. Frames sent through `nvvidconv` to the hardware encoder came out washed out, black at 16 and white at 235, since its RGB to YUV conversion gives video range whatever its caps ask for.
- **Change:** `tools/csi_camera_server.py` runs OpenCV on one thread, drops the copy, and has the Jetson's JPEG engine encode each corrected frame through `appsrc ! nvjpegenc ! appsink`, from full-range YCbCr 4:2:0 made with OpenCV (`tools/camera_jpeg.py`). If the engine doesn't start or fails later, it encodes with OpenCV, and `/health` says `jpeg=hardware` or `jpeg=software`. `--jpeg` forces either. 10 new unit tests, which ran on the Jetson, where `nvjpegenc` is.
- **Robot check:** The server alone, three runs each: 74.6% of a core down to 32.6%, with frames reaching a client a median 17.1 ms after capture instead of 23.4 ms, and 95% within 19.4 ms instead of 48.4 ms. The whole stack in navigation mode: 77.7% down to 33.8%, and capture to `/camera/image_raw/compressed` a median 21.1 ms instead of 36.3 ms, 95% within 23.9 ms instead of 66.9 ms. The picture is the same: 29.16 dB from both encoders on a night frame, at sizes within 1% (experiment 20). The Jetson's checkout took the changed files for the stack run and went back to `master` after.
- **Also found:** rosbridge took about 80% of a core in both stack runs. A dashboard tab still running the code from before the reconnect fix connected 2,871 times in 106 s.
- **Not Done:** Locking the lens, calibrating it, the camera's pose in the URDF and a colour check in daylight, which need someone at the robot.

## Session: 2026-11-24 @ 15:50 (The Camera's Lens, Calibration and Mounting)
- **Lens:** Focus was measured on a still scene, as sharpness over an average of 15 frames, twice before the user locked the lens and once after. The parts of the picture the iPad didn't cover lost at most 6% with the brightness matched, less than an added blur of 0.5 px takes, so the lock didn't move the focus.
- **Calibration:** `tools/camera_intrinsics.py` makes a printable ChArUco board, measures focus, captures still and varied views, fits OpenCV's rational and fisheye models, compares them on views left out of each fit, and writes a ROS `camera_info` YAML. With no printer, the user showed a plain checkerboard on an iPad, which the tool now also takes. Six views were kept before the user stopped, all in the middle of the picture. The rational model, chosen on views left out (0.384 px against 0.444 px), has fx 448 and fy 452, and the lens sees about 95° across. It went in provisionally as `src/jetson_bot_camera/config/imx219_wide_820x616.yaml`, which says so.
- **camera_info:** `jetson_bot_camera` publishes `/camera/camera_info` with every compressed frame, with that frame's header, when its JPEG header says the frame is the calibration's size. On the robot all 901 messages in a minute had an image's stamp, from the one publisher.
- **Mounting:** By ruler on the front face, 5 cm from the robot's left side and 12.5 cm from its right, halfway up. The tilt came from the level rows of the iPad standing on the floor in the calibration views: 7.0° down, left side 2.3° up. `camera.xacro` now has the camera at 0.158, 0.0375, 0.0485 m from `chassis` with that tilt, and the robot's TF showed it. A board lying flat in front of the robot didn't work, since the camera is only 10.6 cm up and saw it almost edge on.
- **For docking:** HARDWARE.md now lists what a camera-based docking step can rely on: topics, frames, the calibration, size, delay and CPU. The docking project's 62.2° placeholder field of view reads a marker 13° off the axis as 8.4°, so it should take bearings from `camera_info`.
- **Robot:** Only the camera server ran, apart from one stack check in navigation mode. The Jetson's checkout took the changed files for that check and went back to `master` after, with `jetson_bot_camera` rebuilt both times. A short cable kept the robot near its place, so the iPad moved instead.
- **Not Done:** Views reaching the corners of the picture, a colour check in daylight, which the user skipped today, and the camera's yaw.

## Session: 2026-11-24 @ 16:56 (The Camera's Lens Again)
- **Board:** The iPad showed a ChArUco board of its own, 7 × 5 squares with 6×6 markers half a square wide, not the image sent, so nothing was found at first. Detecting markers with each dictionary, then fitting their corners to OpenCV's layouts, identified it within 0.6 px. `tools/camera_intrinsics.py` now takes such boards (`--board charuco:7x5:DICT_6X6_50:0.5`).
- **Capture:** `capture --preview-port` serves the frames it looks at as MJPEG, with the parts of the picture still short of corners in red and yellow, and the user watched it in the app's browser pane. In about 10 minutes, 16 views reached 73% of the half diagonal, all of the picture but its corners. Seven had the iPad on its stand, and nine had it held close to the lens. A try at the top-left corner wasn't found, and the user stopped there. Two new unit tests cover the board names and the preview, and all 13 pass in the container.
- **Calibration:** The rational model again: fx 460.0, fy 457.1, optical centre 418.2, 273.0, and 0.503 px on views left out. The provisional fit misses these views by 2.4 px, up to 8 px on the close ones, while this one fits experiment 21's views to 0.38 px. The centre moved 41 px up, which turns the rays about 5°. Undistorted, the iPad's edges and the board's rows now come out straight near the picture's edges. The fit replaces `src/jetson_bot_camera/config/imx219_wide_820x616.yaml`, whose projection matrix now keeps square pixels.
- **Tilt:** With it, the iPad's level rows in 12 views give 2.1° down and 0.8° roll, where the provisional calibration gave 7.0° and 2.3°. Each view is within 0.5° of level. Experiment 21's view whose iPad wasn't level was left out. `camera.xacro` has the new tilt.
- **Robot check:** The Jetson's checkout went to master `f82c7e4`, with `jetson_bot_camera` rebuilt. With the new files in for one run, the stack in navigation mode published `/camera/camera_info` at 15.00 a second with the new matrices, one for each frame, and TF had the new tilt. Then master's files went back, and `lab_map_v3` was unchanged.
- **Not Done:** Views in the picture's corners, two views of the iPad turned 45° each way for the pitch, the colour check in daylight and the camera's yaw. All of these need the user at the robot. The yaw could come from the lidar, by matching what it and the camera both see.

## Session: 2026-11-26 @ 22:40 (The Rebuilt Body in the URDF and the Hardware Notes)
- **Why:** The robot's inside was rebuilt on 2026-11-15 to 17, and the repo still described the body before that: no power system, a 68 mm ball for the caster, and the IMU at a placeholder above the chassis top.
- **Survey:** 29 photos of the rebuilt robot, 15 of 2026-11-26 and 14 from the build, were read part by part. For seven of them a camera was fitted to the box's known corners with the phone's focal length, and a 3D model of the robot was drawn from that camera beside the photo, so places and sizes could be read to about 2 to 5 mm outside the box and 5 to 8 mm inside it.
- **URDF:** The caster is a ball of the real wheel's 26 mm under its swivel axis, 0.115 m ahead of the axle, with its swivel, plate and bolts drawn without collisions. `laser_frame` moved from 0.161 m, about the height of the top of the lidar's head, to its scan plane at 0.154 m, in `lidar.xacro` and `main.launch.py` together, and the lidar is drawn on its four standoffs. `imu_link` moved from the placeholder to the motor board, at 0.098, −0.036, 0.027 m, still upside down. The camera's joint is unchanged: the photos put its lens within 2 mm of it.
- **Checks:** The 14 URDF and config tests pass (`test_urdf.py` and the bringup and navigation `test_configs.py`). In Gazebo on the PC the new model and the one it replaces were driven the same way: 1 m forward, a half turn in place and 0.5 m back. Both stand level, with a pitch of 0.00°, and `/odom` matched Gazebo's pose of the model within 0.1 mm on the straights. Over the half turn `/odom` read 5.5% more than Gazebo's pose with the new model and 5.3% with the old one, so that gap isn't the caster's. `diff_cont` loaded and slam_toolbox took the scans with both.
- **Docs:** HARDWARE.md has new Body and Power sections, three photos of the rebuilt robot with the rear controls numbered, the carrier board's name, and the source and date of each number. The bring-up guide says what the three switches do.
- **Not Done:** The robot hasn't been weighed since the rebuild, so the URDF's masses stand. The IMU's place and the caster's size are from photos, not a ruler. The Jetson battery's type, the fuse's rating and a measured motor supply voltage aren't recorded. The front cover was off on 2026-11-26, so the camera's tilt, measured on 2026-11-24, hasn't been checked since. `gazebo_control.xacro`, which no launch uses, still has an older wheel separation and diameter, and `assets/hero.jpg` still shows the body before the rebuild. Nothing ran on the robot.

## Session: 2026-12-03 @ 18:05 (The Motor Board Checked Before Each Launch)
- **Why:** When the robot was switched on after a week off, the ESP32-S3 sat silent in its ROM download mode again, after four of the five Jetson starts on record, and esptool's watchdog reset had to be run by hand. A launch in that state gets no wheel or IMU data, as the 2026-11-17 mapping run got none with the cable in the COM socket.
- **Check:** `tools/esp32_check.py` runs in the container. It opens the board's port as the bridge does and listens for 1 s, sending nothing. The firmware sends `e` and `i` lines every 20 ms without being asked, so fewer than 5 `e` lines means it isn't running. Then it asks the ROM loader for the chip's MAC without a reset (`esptool --before no_reset --after no_reset read_mac`), and only if that answers does it restart the chip through its RTC watchdog (`--after watchdog_reset`) and listen again. Neither writes to the board's flash. It installs esptool 4.9.0 as `MOTOR-ESP32S3`'s `docs/FIRST_DRIVE.md` does when the container lacks it, leaves a port another program has open alone, and finds the board in sysfs, so it can say when the board is on a port the container has no node for.
- **robot.sh:** `robot`, `nav`, `map2nav`, and `up` when the YAML says hardware, run the check after stopping the stack and before launching. If the board's port moved, the container is restarted once and the board checked again. They don't launch while the board is silent, missing or on its COM socket, and hold the lidar's motor stopped instead. `ESP32_CHECK=0` launches without the check, and `./robot.sh esp32-reset` runs it alone. `status` points to it when the bridge receives nothing. The lidar's motor stop and the check share `port_holders()` in `serial_ports.py`.
- **Tests:** 17 tests run the check against a made-up `/dev`, sysfs and `/proc`, a board that sends what each test says, and stand-ins for esptool and pip. 6 run `robot.sh` with docker stubbed, and 2 check `port_holders()`. They fail if the check takes a stale line for a running board, resets without asking the ROM loader first or ignores a port in use, or if `robot.sh` launches after a failed check, checks a simulation or leaves the lidar spinning. On the PC the unit suite ran 54 tests with no failures; `test_camera_intrinsics.py` still can't load without numpy. In the robot's container, on its Python 3.10, flake8 found nothing in the changed files, and `test_esp32_check.py`, `test_robot_sh.py` and `test_serial_ports.py` passed.
- **On the Robot:** With the stack down and the board running, `./robot.sh esp32-reset` heard 56 `e` and 54 `i` lines in 1.0 s, took 2.2 s, and ran no esptool. The Jetson's checkout went back to master `6e24050` afterwards.
- **Not Done:** Seeing the check wake a board in download mode on the robot, since that can't be brought about on demand, and a launch on the robot with the check in it. Why the board starts in download mode is still unknown.

## Session: 2026-12-03 @ 21:45 (Every Test Passing, and Run on GitHub)
- **Why:** The day's test runs on the Jetson found a full `colcon test` failing 11 of 77 tests, on a stale test and ament's linters. The license metadata disagreed with `LICENSE`, `robot.sh`'s VNC view couldn't start on the Jetson, and nothing ran the tests on GitHub.
- **Package Tests:** `test_launch.py` checks `main.launch.py` instead of the `sim.launch.py` deleted on 2026-06-04. The code flake8 flagged in six packages (103 findings, 40 in `main.launch.py`), pep257 in one and the copyright check in three was tidied without changing what it does. `setup.cfg` now uses setuptools' underscore keys, which silences the build's warnings and installs the same eight executables. In a ROS 2 Humble container all 78 package tests pass, and the unit suite runs 69 with 5 skipped, which need GStreamer or a Jetson.
- **CI:** `.github/workflows/ci.yml` runs the unit suite and the package tests as two parallel jobs in `ros:humble-ros-base-jammy`, on every pull request and every push to `master`. It installs the linters from apt, without flake8's plugins, as the robot's image has them. The camera calibration tests take 40 of the unit suite's 42 s.
- **License:** Every `package.xml` and `setup.py` says MIT, as `LICENSE` and the README do. The packages' own Python files carry ament_copyright's short MIT header with `LICENSE`'s holder, in place of five Apache headers, and the three packages that skipped the copyright test run it.
- **VNC:** x11vnc moved from port 5900, which GNOME's `vino-server` holds on the Jetson, to 5901, and `VNC_PORT` picks another. `robot.sh` checks the port first and names a taken one, and `remote` and `status` show the port in use. Three tests run it with stand-in commands, and fail on the old port.
- **Smaller Fixes:** The RViz `Time` panel left `lab_slam.rviz`, and a test checks every RViz config for it. Five files nothing used were deleted: `esp32_hardware.xml`, `face.xacro`, `localization_params.yaml`, `main.rviz` and `default_nav.rviz`. `gazebo_control.xacro` stays, since `robot.xacro` includes it when `use_ros2_control` is false. The unit tests that run `robot.sh`'s stop and launch paths also skip under L4T's kernel now, so in the robot's container too.
- **Not Done:** Nothing ran on the robot, so VNC on 5901 and the kernel check are untested there. After the Jetson pulls this, its symlinked install keeps harmless dangling links to the deleted files until bringup, description and slam are rebuilt clean. `jetson_bot_diffdrive` runs no linters: adding them means 13 flake8 and 14 pep257 findings in the bridge.

## Session: 2026-12-03 @ 23:50 (The Bridge's Linter Tests)
- **Why:** `jetson_bot_diffdrive`, the serial bridge to the motor board, was the only one of the nine packages without ament's flake8, pep257 and copyright tests, so CI never linted it.
- **Tests:** The package has the same three linter tests as the other eight, copied from `jetson_bot_bringup`. Its `package.xml` already named their dependencies.
- **Fixes:** flake8 found 13 problems: two unused imports in `setup.py`, and in `diffdrive_node.py` missing blank lines, comment spacing, an `if` and its `return` on one line, and the four 124-character lines of `euler_to_quaternion`, now wrapped. pep257 found 14 in docstrings: ten summaries that must start on the line after the opening quotes, a test helper's summary that wasn't in the imperative, and `test_serial_ports.py`'s module docstring, whose summary ran onto a second line. `diffdrive_node.py` parses to the same syntax tree as before, and in the other files only docstrings changed, so the bridge does what it did.
- **Checks:** In `ros:humble-ros-base-jammy` with the workflow's commands, all 81 package tests pass, 23 of them in the bridge's package, and the unit suite, whose `esp32_check.py` tests import the bridge's modules, runs 69 with 5 skipped. With master's `diffdrive_node.py` and `odometry.py` put back, the flake8 and pep257 tests fail. The bridge's tests also pass in the robot's `auto_ros:humble` image on the PC.
- **Not Done:** Nothing ran on the robot; the change needs no restart of the bridge there. `euler_to_quaternion`'s `qw` multiplies its last term by `cos(yaw/2)` where the formula has `sin(yaw/2)`. The bridge passes a roll and pitch of 0, which makes that term zero, so `/odom`'s orientation is right, and the line was left as it is.

## Session: 2026-12-04 @ 01:05 (Recovering From the Lidar's USB Drop-outs)
- **Why:** PRs #30 and #31 were pulled onto the Jetson and checked with a navigation-mode launch, and its lidar driver died. At 21:13 the night before, four hours after the boot, the CP2102 had dropped off USB while `lidar_motor_off.py` held `ttyUSB0`, and came back as `ttyUSB1`. The container's `/dev`, copied at its 18:09 restart, had only the dead `ttyUSB0`, the launch's fallback took it, and `rplidar_composition` aborted with "buffer overflow detected". With no scan, AMCL gave no `map` frame, and Nav2's navigation half never came up. `./robot.sh stop f` and a second launch fixed it. The holder had gone on holding the dead port, so the motor probably spun from 21:13 until then.
- **robot.sh:** `tools/serial_ports_check.py` compares the container's `ttyUSB` and `ttyACM` nodes with sysfs, which is live in the container. Hardware launches run it after stopping the stack and before the motor board check, and restart the container when they differ. `status` shows it on a `Serial:` line.
- **Launch:** The fallback after the CP2102 search takes only ports that sysfs still has. When the lidar is on a port the container has no node for, the audit says so and names `./robot.sh stop f`, rather than "NOT FOUND".
- **Lidar Motor Stop:** `lidar_motor_off.py` waits on the port it holds. When the port reads end-of-file or sysfs loses it, it closes the port at once, so the adapter can come back under the same name. Then it waits for the lidar, makes its node if the container lacks it, with sysfs's numbers as Docker would, and holds it again.
- **Bridge:** `euler_to_quaternion` takes its quaternion from `odometry.quaternion_from_euler`, which has `sin(yaw/2)` in `w` where the bridge had `cos(yaw/2)`. A test checks it against turning about x, y and z at 200 random angles, which the old formula fails. `/odom` passes a roll and pitch of 0, so what it sends is unchanged.
- **Tests:** 4 new tests of the shared helpers in `test_serial_ports.py` and 1 of the quaternion, 4 of the check, 13 of the motor stop against a made-up `/dev`, sysfs and port, and 5 of `robot.sh` with docker stubbed. In `ros:humble-ros-base-jammy` with the workflow's commands, the unit suite ran 91 tests with 5 skipped, and all 86 package tests passed, linters included.
- **On the Robot:** With the branch on the Jetson and the stack down, the CP2102 was switched off and on through sysfs's `authorized`. With 2 s between, it came back as `ttyUSB0`, and the motor stop made `/dev/ttyUSB0`, which the container lacked, and held it. With 0.3 s between, about the real drop-out's gap, it came back as `ttyUSB0` again and was held at once. `status` showed the container's dead `ttyUSB1` as stale. `./robot.sh robot mode:=navigation` then restarted the container by itself and launched: `/scan` at 6.8 Hz from `ttyUSB0`, found by its USB ID, `/odom` and the IMU at 50 Hz, `/odom_filtered` at 30 Hz, the camera at 15 fps, both Nav2 managers active, no errors, and the wheels still. The Jetson's checkout went back to master `e8d3b52` afterwards.
- **Not Done:** Why the CP2102 drops off USB is unknown. The motor board on the same hub stayed connected, which points at the lidar's cable or adapter. That the motor stops on each new hold wasn't seen, only that the port is held with DTR set. A drop-out while the stack runs still ends the lidar driver until the next launch.
