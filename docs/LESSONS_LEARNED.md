# Lessons Learned

This file captures the "Hard-Won" knowledge of the project. Consult this before debugging "Active but Silent" nodes or TF disconnection issues.

## ⚠️ Known Pitfalls & Anti-Patterns

### 1. Controller Naming (ROS 2 Foxy Bug)
The `diff_drive_controller` in ROS 2 Foxy is extremely sensitive. 
*   ❌ **Don't:** Use singular joint names like `left_wheel_name: "name"`. This results in "Wheel names parameters are empty" errors.
*   ✅ **Do:** Use plural list format: `left_wheel_names: ["joint_name"]`. Even for a single wheel.

### 2. The "Ghost Joint" (Broadcaster Hang)
*   ❌ **Don't:** Include `fixed` joints (like the `caster_wheel_joint`) in the `joint_state_broadcaster` list.
*   ✅ **Do:** Only list motorized joints. Broadcasters wait for a state interface that fixed joints don't have, which can cause the entire node to hang silently.

### 3. Simulation Time Drift
*   ❌ **Don't:** Let Gazebo run on its own clock while ROS nodes use system time. This creates "disconnected islands" in the TF tree.
*   ✅ **Do:** Ensure `use_sim_time: true` is set globally in the controller YAML and passed to nodes like RViz2.

### 4. Frame Source of Truth (REP 120)
*   ❌ **Don't:** Use `base_link` as the odometry root.
*   ✅ **Do:** Use `base_footprint`. 
*   **Context:** The system is standardized to `map -> odom -> base_footprint -> base_link`. `base_footprint` is the floor projection, and `base_link` sits on the axle line at chassis-floor height. Standardizing to `base_footprint` ensures Lidar data is correctly projected to the Map.

### 5. Wait for Physics (Gazebo Startup)
*   ❌ **Don't:** Launch controller spawners or SLAM/Navigation nodes immediately after starting Gazebo.
*   ✅ **Do:** On Docker-on-Mac, Gazebo takes 25-35s to initialize its physics engine. Set a delay of at least **90s** for controller spawners and **120s** for higher-level stacks like AMCL/Nav2.

### 6. Foxy Parameter Redeclaration
*   ❌ **Don't:** Blindly use `declare_parameter('use_sim_time')` in Python nodes.
*   ✅ **Do:** ROS 2 Foxy sometimes pre-declares this via `ros-args`. Use `if not self.has_parameter('use_sim_time'):` to prevent crashes.

### 7. Configuration Priority (YAML vs CLI)
*   **Discovery:** ROS 2 Launch arguments with defaults were overriding the `unified_robot_config.yaml` even when not passed.
*   ✅ **Fix Applied:** Refactored `main.launch.py` to use empty defaults for CLI arguments. 
*   **Behavior:** The system now correctly treats the YAML as the "Source of Truth" for `./robot.sh up`. CLI arguments (like `./robot.sh nav`) still act as temporary overrides.

## 🚀 Performance & UI Optimization

### 8. Fast Testing: Headless Mode
*   **Discovery:** Gazebo rendering (`gzclient`) is the main CPU bottleneck.
*   ✅ **Do:** Set `headless: true` in `unified_robot_config.yaml` to run physics in the background.
*   **RViz Synergy:** You can keep `viz: true` while `headless: true`. This gives you the RViz interface for path planning verification without the heavy Gazebo overhead.

### 9. Navigation: The "Missing Map Frame" Startup Bug
*   **Discovery:** RViz often reports "Frame [map] does not exist" on startup, even if the map is loaded.
*   **Cause:** AMCL waits for an `initial_pose` before it publishes the `map -> odom` transform.
*   ⚠️ **Foxy Warning:** AMCL in ROS 2 Foxy requires the array format: `initial_pose: [0.0, 0.0, 0.0, 0.0]`. Using a dictionary (`x: 0, y: 0...`) will fail silently. Unverified: the Humble file (`nav2_params_humble.yaml`) uses `initial_pose.x/.y/.z/.yaw`, and both files hold only zeros, which are AMCL's defaults, so neither format has really been tested.
*   ✅ **Fix Applied:** Updated `nav2_params.yaml` with the correct array structure.

### 10. Movement & Topic Remapping
*   **Discovery:** Navigation was active and planning paths, but the robot wouldn't move.
*   **Cause:** Nav2 talks on `/cmd_vel`, but `ros2_control` listens on `/diff_cont/cmd_vel_unstamped` by default.
*   ✅ **Fix:** Added remapping in `ros2_control.xacro` and updated Web UI to use the industry standard `/cmd_vel`.

### 11. RViz Panel Stability
*   **Discovery:** RViz failed to load specific configurations with an error regarding `rviz_common/Time`.
*   **Fix:** Remove the `Time` panel from `.rviz` config files. In containerized environments (Xvfb), non-essential panels can cause plugin loading crashes. No config has it since 2026-12-03, and `test_configs.py` checks that.

## 🛡️ Debugging Habits

1.  **The "Rule of Two":** If a configuration change or fix fails twice, **STOP**. Don't try a third variation. Re-read the source code and check your assumptions.
2.  **Verify the "Active but Silent" Paradox:** If topic hz is 0 but status is Active, it's a naming/interface mismatch. Use `ros2 param dump`.
3.  **Clock First, TF Second:** Never debug "Unknown Frame" errors until you have verified that the simulation clock is ticking and `use_sim_time` is correctly propagated.

## 🔍 Technical Implementation Notes

### VNC / GUI Architecture
Since macOS Docker Desktop cannot forward X11 correctly, we use:
*   `Xvfb :99` (Virtual Framebuffer) inside the container.
*   `x11vnc` to expose the display on port 5901 (`VNC_PORT`). On the Jetson, GNOME's own screen sharing, `vino-server`, holds 5900, and with host networking x11vnc then only logged "could not obtain listening port" (2026-12-03). `robot.sh` now names a taken port before it starts x11vnc.
*   `openbox` as the window manager.
*   **Env Vars:** `QT_X11_NO_MITSHM=1`, `LIBGL_ALWAYS_SOFTWARE=1`, `GALLIUM_DRIVER=softpipe`.

### Process Lifecycle & "Zombies"
If `robot.sh stop` fails to terminate Gazebo, it is usually because `gzserver` is still holding the socket. Use `pkill -9 -f gzserver` to clear the slate. On the old Mac setup with port forwarding, an open VNC port only meant Docker was listening. With host networking, which the robot uses, it means some program on the host is listening, which may not be x11vnc.

## 🐳 ROS 2 Humble Docker (Added 2026-08-18)

*   **Default image is Humble.** `./robot.sh image` builds `Dockerfile.humble` → `auto_ros:humble`. Foxy is still available: `ROS_DISTRO=foxy ./robot.sh image`.
*   ❌ **Don't:** Install `ros-humble-ros-gz` in this image. That is Gazebo Fortress. This workspace uses Gazebo Classic plugins (`libgazebo_ros_*.so`, `libgazebo_ros2_control.so`).
*   ❌ **Don't:** Reuse a Foxy `install/` tree inside the Humble container. Run `./robot.sh clean && ./robot.sh build` after switching distro.
*   ✅ **Do:** Install `gazebo-ros-pkgs` + `gazebo-ros2-control` only when apt has them (Humble amd64). On arm64 those debs are unpublished because jammy has no `gazebo11`/`libgazebo-dev`. Hardware mode, SLAM and Nav2 run. Nav2's first goal on the robot was on 2026-11-24.
*   Launch already switches `spawner.py`→`spawner`, slam `params_file`→`slam_params_file`, and Nav2 to `nav2_params_humble.yaml`.
*   **Current target:** Jetson Xavier NX (L4T R35, Ubuntu 20.04 host) running the Ubuntu 22.04 Humble image through Docker. The robot no longer uses a Jetson Nano. Its native Foxy scripts (`setup_jetson.sh`, `robot_nano.sh`) are kept only for reference.
*   **`use_sim_time` for SLAM:** `online_async_launch.py` passes the launch argument after the params file, so it always beats any value in `mapper_params.yaml`. Tested both ways on 2026-11-05, so don't set it in that YAML.
*   **Serial Ports:** Launch looks for the ESP32 and lidar by USB ID because `ttyACM` numbers change after an ESP32 reset. The CP2102 adapter is the lidar. The container has no `/dev/serial/by-id`, so for the ESP32 launch also reads the USB IDs from `/sys/class/tty`, which it has. The ESP32-S3's serial link is its native USB socket, the one next to the RGB LED (`303a:1001`). Launch takes that before the board's COM socket (a CH343, `1a86:55d3`), and takes the COM socket only with a warning, since the firmware doesn't talk there. The bridge's own search and `./robot.sh status` follow the same rules from `jetson_bot_diffdrive/serial_ports.py`: each once had its own list of names, and they drifted apart. The lidar is taken by its CP2102 too, by name or, in the container, by USB ID (`10c4:ea60`), also from `serial_ports.py`. ⚠️ Only when no CP2102 is found does launch fall back to the first `/dev/ttyUSB*`, so a second USB serial device could then be picked by mistake. The ESP32-CAM's CH340 (`1a86:7523`) appears as `/dev/ttyUSB*`, so on a data cable it can be taken for the lidar, and opening its port resets the camera. Power it without a data connection on the robot. Restart the container after plugging in USB devices, or it won't see them.
*   **ESP32-CAM Firmware:** Source is `github.com/jakhon37/myESP32CAM-BLACKBOX`. It serves one request at a time, so `/status` hangs while anyone holds `/stream`. `/capture` saves a copy to the SD card on every call, so read frames from `/stream`. Frames carry no timestamps. `/fps?val=N` changes the rate limit until the next reboot. Idle ping doesn't measure video delay. Its programmer board stays in reset if DTR and RTS are held active, so clear them before opening the serial port. Pin the PlatformIO platform, because unpinned it now jumps to Arduino core 3.x.
*   **Motor Firmware:** Since 2026-11-10 the ESP32-S3 runs `MOTOR-ESP32S3`'s `quadrature-speed-control` branch, IMU included, and since that evening `gyro-offset-learning`, which adds gyro offsets learned at rest. Since 2026-11-23 it runs `swapped-motor-plugs`, which is `main` with the left and right pin sets swapped for the robot's swapped motor plugs, and the floor feed-forward measured that day. Since 2026-11-24 it runs `stamp-encoder-lines`, which adds to each `e` line the time its counts were read. The old build it replaced was never committed and is kept as a 16 MB image outside git. That repo's `tools/wheel_test.py` and `docs/FIRST_DRIVE.md` drive and measure the wheels without ROS.
*   **CSI Camera:** Argus (`nvarguscamerasrc`) exists only on the Jetson host, not in the Ubuntu 22.04 Humble image. So the host reads the camera and streams JPEG to the container through `tools/csi_camera_server.py`. The kernel looks for a CSI camera only at boot. A camera plugged in later, or whose ribbon has come loose, shows `imx219 ... error -121` and no `/dev/video0` until the Jetson boots with it seated, so plug it in with the power off. Only one program can hold the camera at a time.
*   **Camera Colour:** With the Jetson's default tuning, the wide-angle IMX219 gives a magenta cast that turns pink toward the edges. Measure it on white paper over the lens, and correct only red and blue against green, so uneven light on the paper doesn't matter. Aim for neutral grey, not the middle's colour: the camera's white balance balances the pink edges against a cyan middle, so matching the middle turns everything cyan. Apply the gains as one `cv2.multiply` of the BGR frame by a 3-channel 8-bit map with `scale=1/128`, which takes about 0.5 ms for 820×616 on the Jetson.
*   **Camera in the Web UI:** Use `web_video_server`'s `type=ros_compressed` for a camera that publishes JPEG, and `/stream` passes the frames on untouched. `type=mjpeg` subscribes to the raw topic, so the camera node decodes every frame and `web_video_server` encodes it again. With one browser watching on 2026-11-23, that cost the camera node 62% of a core and `web_video_server` 26%, against 2.6% and 3.1% with `ros_compressed`. A stream with no frames raises no error in an `<img>`, so check `naturalWidth` after a few seconds before falling back.
*   **Web UI Updates Reach Browsers:** The Web UI's server sends `Cache-Control: no-cache`, so browsers ask for each file again and get `304 Not Modified` when it hasn't changed. Without it they kept `app.js` for days, and a normal reload ran the old code.
*   **Large Messages from rclpy:** Assigning `bytes` to a `uint8[]` field (`Image.data`, `CompressedImage.data`) makes the generated setter check every element in Python. That took about half a second for one 820×616 `bgr8` image and held the camera node to 1.7 fps. Assign `array.array('B', data)` instead. Publish the newest frame from its own thread, so a slow subscriber drops frames rather than building a backlog in the stream.
*   **OpenCV's Threads in a Camera Loop:** OpenCV starts a thread per core for operations like `cvtColor` and `multiply`, and on 820×616 frames each takes about a millisecond, so the threads spend more CPU waiting for work than working. On the Jetson the camera server took 75% of a core with the default pool and 53% with `cv2.setNumThreads(1)`, at the same frame rate and delay. Set it in any program that handles one stream of frames. Copies count too: in PyGObject a mapped buffer's `info.data` is already a copy, and one more `numpy` copy of each 2 MB frame cost another 11% of a core and doubled the slowest frames' delay.
*   **Hardware JPEG Needs Full-Range YCbCr:** `nvjpegenc` encodes the YCbCr samples it is given, and decoders read a JPEG's samples as full range, 0 to 255. `nvvidconv`'s RGB to YUV conversion gives video range, 16 to 235, whatever colorimetry its caps ask for, so frames sent `appsrc ! nvvidconv ! nvjpegenc` came out washed out, black at 16 and white at 235, at the same file size. Convert on the CPU with OpenCV's YCrCb, which uses JPEG's full range, and hand `nvjpegenc` I420: luma from `COLOR_BGR2GRAY`, which has the same weights, and chroma from a half-size YCrCb, 1.9 ms a frame against 6 ms for a full-size conversion. GStreamer pads I420 rows to 4 bytes, so at 820 wide each chroma row is 412 bytes, not 410. A buffer laid out as OpenCV lays it out is the wrong size, and the pipeline gave nothing.
*   **Calibrating a Wide Lens with OpenCV 4.5:** `calibrateCamera`'s default SVD solver took 16 s for 30 views and 0.04 s for 3, while `CALIB_USE_LU` took 0.5 s for 30 with the same result. Its own starting point assumes no distortion. On two simulated wide lenses with a focal length of 330 pixels, it ended at 440 and 704, 0.9 and 1.6 pixels off the corners. Started from a few focal lengths, with k1 to k3 fitted first and the principal point held, then the rest freed, both came within 0.3% and 0.14 pixels, the simulated noise. With all eight terms, the rational model matches the corners it was fitted on but can bend badly where no view reached, so compare models on views left out of the fit, and get views into the corners: six views that reached only the middle of the picture left the robot's calibration 1 to 2 degrees uncertain. A target needs no printer: a screen is flat and lights itself, and its size only matters for distances. A plain checkerboard is found only when wholly in view, which keeps it away from the picture's edges, and a ChArUco board is found in part. OpenCV 4.5's ChArUco board has its origin at the bottom-left with y up, and the top-left square's colour depends on the number of rows, which later versions changed, so make the board with the OpenCV that detects it, and check it by detecting it on the print.
*   **Camera Tilt from a Level Target:** The camera is 10.6 cm above the floor, so a board lying flat in front of it is seen almost edge on. A tablet there lost contrast and caught reflections, the whole board was never found, and blocks of it gave tilts from 14 to 53 degrees. A board standing upright works instead: its rows are level, so views of it turned to different angles give the up direction, and with it the camera's pitch and roll (`camera_intrinsics.py tilt`). At least one view must be turned well away from facing the camera, or the pitch isn't fixed.
*   **Test an Old Calibration on New Views:** Six views in the middle of the picture put the optical centre 41 pixels from where 16 views across it put it, though its standard deviation read 9. With no views near the edges, the centre trades against the rational model's eight distortion terms, and the fisheye fit to the same views had put it 24 pixels away, which was the warning. The camera's tilt, measured with that calibration, was off too, 7.0° for 2.1°. A room picture couldn't tell, since calibration and tilt together still put the horizon in the right place. The old fit missed the new views by 2.4 pixels, where the new one fitted the old views to 0.38. Change the calibration and the tilt together.
*   **Find Out Which Board Is Shown:** Sent an image of the tool's board, the user showed another ChArUco board on the iPad, and nothing was found. Detecting markers with each of OpenCV's dictionaries named its markers. Fitting their corners to OpenCV's layouts gave its size and the markers' share of a square within 0.6 pixels, so it could be used as it was.
*   **Show Whoever Holds the Board What's Missing:** A live view with the parts of the picture still short of corners in red let the user place the board without a list of poses. Views of the iPad on its stand covered the middle. Held close to the lens and running off the picture, the board reached its left and right edges.
*   **Motor Board Silent After a Power Cut:** On 2026-11-23 the ESP32-S3 came back in ROM download mode (`boot:0x2`, "waiting for download") and sent nothing. Its strapping register said download mode, though GPIO0 read high. Resets through RTS kept it in download mode, even with DTR low. With nothing else holding the port, a watchdog reset re-reads the boot pins and starts the firmware. It writes nothing to the board. In the container: `PYTHONPATH=/tmp/esptool/lib python3 -m esptool --chip esp32s3 --port /dev/ttyACM0 --before no_reset --after watchdog_reset --no-stub read_mac`, with the esptool that `MOTOR-ESP32S3`'s `docs/FIRST_DRIVE.md` installs. Unplugging the board for 5 s also works. The board's COM socket (a CH343, `1a86:55d3`) also shows up as `/dev/ttyACM0`, but the firmware talks only on the native socket, so a cable in the COM socket gives a bridge that connects and receives nothing. The board came up in download mode again after the Jetson started on the evening of 2026-11-23 and on 2026-12-03, so since 2026-12-03 `robot.sh` checks for it before every hardware launch and runs the watchdog reset itself, see Motor Board Start-up Lessons.

## 🧩 Hardware & Dependency Insights

### 1. Removed Hardware Plugin (`diffdrive_arduino`)
*   **Context:** The physical robot once relied on a custom `diffdrive_arduino` hardware interface plugin for `ros2_control`, and its source was missing from the workspace.
*   ✅ **Fix Applied:** The plugin is gone from the non-sim xacro. On hardware, the Python bridge `jetson_bot_diffdrive` talks to the ESP32, so the hardware path no longer needs `libdiffdrive_arduino.so` or `controller_manager`.

### 2. Gazebo Physics: Ground Clipping
*   **Discovery:** The robot appeared "stuck" even with active nodes. RViz showed wheels underground and chassis touching the floor.
*   **Cause:** Mismatch between URDF origin and the floor plane.
*   ✅ **Permanent Fix:** Refactored URDF so `base_footprint` is at the floor level ($z=0$) with `base_link` offset 56 mm above it. 
*   ✅ **Spawn Fix:** Updated `main.launch.py` to spawn with `-z 0.06`. This ensures the wheels clear the ground and the physics engine can apply traction.

## 🛡️ Physics & UI Lessons (Added 2026-06-05/06)

*   **Finalized Digital Twin (2026-06-07):** The URDF's dimensions (wheel separation, radius, clearance, chassis box) match manual measurements of the hardware. Encoder scale, IMU pose and mass were not part of that check.
    *   **Wheel Separation:** 0.212m (Center-to-center)
    *   **Wheel Radius:** 0.034m (3.4cm)
    *   **Ground Clearance:** 0.056m (5.6cm floor-to-chassis)
    *   **Total Weight:** 1.4 kg recorded, before the rebuild of 2026-11-15 to 17. The URDF's link masses add up to 1.7 kg.
*   **URDF Structural Standard:** 
    *   `base_footprint` is at floor level ($z=0$).
    *   `base_link` is on the axle line at the height of the chassis floor ($z=0.056$). The chassis box is centred 6.1 cm ahead of it.
    *   Children of `base_link` or `chassis` are placed by their height above the chassis floor, so don't add the ground clearance again.
*   **Lidar Offset Logic:** `laser_frame` is the RPLidar A1's scan plane, at `x=0.064` (forward of axle) and `z=0.154` above the chassis floor, which is 0.210 m above the ground: the 9.7 cm chassis, standoffs of about 3.6 cm, and 2.1 cm from the lidar's mounting face up to the plane. The 6.4 cm mount height measured in June matches the top of the head, 0.9 cm above the plane, and stood in the URDF as `z=0.161` until 2026-11-26. Its 0° points straight ahead since it was remounted on 2026-11-23, so `laser_joint`'s yaw is 0. Before that it pointed to the robot's right, at −90°.
*   **Clearance Check:** With `wheel_separation: 0.212m` and a 17.8cm chassis, each chassis side is **1.7cm** from the wheel's centre plane, leaving a 0.4 cm gap to the inner face of the 2.6 cm wide wheel. This eliminates numerical jitter and "explosive" repulsion in Gazebo.
*   **The Overlap Paradox:** Gazebo Classic can handle internal geometry overlaps IF stiffness (`kp`) is extremely high (1M+). If you lower `kp` to "optimize" performance, the collision energy is unlocked, causing sliding. Fix geometry FIRST before softening physics.
*   **AMCL-Centric UI:** When visualizing paths or goals in a robot-relative UI, always transform from the Map frame using `/amcl_pose`, not `/odom`. Odometry drift will cause the path to "float" away from the Lidar walls; AMCL keeps them anchored.
*   **Build Synchronization:** New files in `src/` aren't visible until a modular build (`./robot.sh build`). The workspace uses `--symlink-install`, so edits to existing `.yaml`, `.xacro` or `.js` files often apply on the next launch, but rebuild when in doubt.
*   **Inflation Scaling:** Lower `cost_scaling_factor` values make walls look thicker in the costmap, and higher values give sharper boundaries. Both Nav2 configs use 3.5.
*   **Modular Architecture (ES6):** The Web UI now uses native ES6 modules. 
    *   ❌ **Don't:** Mix `import` statements with legacy script tags in `index.html`. Use `type="module"`.
    *   ✅ **Do:** Maintain the `app.js` as the central orchestrator to prevent circular dependencies between sub-managers.
*   **The Pose Fallback Rule:** UI components that transform Map coordinates (like Goals or Paths) must have a fallback. If `/amcl_pose` is empty, the UI should use `/odom` relative to the map origin to prevent "Zero-coordinate jumping."
*   **Initial Settings Sync:** Always sync UI input values to the internal JS `config` object during `init()`. Relying solely on `change` events means the first connection will use incorrect defaults if the user doesn't touch the inputs.
*   **Lidar Front Sector:** For safety metrics, calculate "Front Distance" using a narrow sector (±10°) rather than the whole scan. This keeps peripheral walls from skewing the reading in hallways. In the Web UI it only colours a label and logs; nothing stops automatically.
*   **Python Serial Bridge:** The bridge reads with non-blocking `in_waiting` reads (10 ms timeout) and its own `\r`/`\n` splitter, so it never blocks the ROS thread. Ensure the ESP32 protocol is human-readable (`m v_l v_r\r`) for easy debugging with tools like `minicom` or `screen`.
*   **Odometry Calculation:** On hardware the bridge doesn't broadcast TF (`publish_tf: False`). The EKF publishes `odom -> base_footprint` at 30 Hz while `/odom` runs at about 50 Hz. A bridge that does broadcast TF should keep it in step with its odometry, or the Web UI and RViz will shake.

## 🍎 macOS & ESP32-S3 Stability (Added 2026-06-08)

*   **Serial Thread-Safety:** On ESP32-S3, never call `Serial.print` from a high-priority FreeRTOS task on a different core than the main loop. This causes race conditions that make the USB device "drop" from the Mac host, leading to "Device not configured" errors.
*   **Mac Socat Flags:** For stable serial-to-network bridging on Mac, use `ispeed=115200,ospeed=115200` and `raw` mode. Avoid the legacy `b115200` flag.
*   **Bridge Auto-Healing:** Physical USB ports on Mac often reset after a firmware flash. Always run bridges in a monitor loop (`while true; do socat... done`) to ensure the Docker container doesn't lose connectivity permanently.
*   **The "Nuclear" Clean:** When changing package installation paths (via `setup.cfg`), a standard `colcon build` is not enough. You must run `./robot.sh clean` to delete the old `install/` symlinks, or ROS will try to execute non-existent binaries and crash the whole launch.
*   **JointState Velocities:** Web-based RPM displays usually depend on the `velocity` array in `/joint_states`. If your hardware bridge only publishes `position`, the UI will show `NaN`. Always populate both arrays.
*   **Hardware Audit Guard:** To prevent "Total Launch Failure" on machines without sensors, wrap hardware node launches in `os.path.exists()` checks and disable downstream stacks (SLAM/Nav) if critical topics won't be available.

## 🧪 Gazebo Check Lessons (Added 2026-11-09)

*   **Name Every Sensor Frame:** Gazebo merges links on fixed joints into `base_footprint`, so a sensor plugin without `<frame_name>` stamps its data `base_footprint`. The IMU is mounted upside down (roll π), so its unnamed data turned the EKF's heading the wrong way once `diff_cont` stopped publishing TF. ROS 1's `<frameName>` is ignored too, which left the simulated camera's images stamped `base_footprint`.
*   **rosbridge Throttling Drops Messages:** Inside a subscription's `throttle_rate` window, rosbridge 2.0.8 discards messages rather than delaying them, unless `queue_length` is set. Don't throttle topics that publish only on a change, like Nav2's goal status, which lost CANCELED that way.
*   **Who Publishes a Transform:** Humble's `diff_drive_controller` keeps a `/tf` publisher even with `enable_odom_tf: false`, and ROS 2's `tf2_monitor` doesn't name broadcasters. To show the EKF is the only source, compare each `odom -> base_footprint` sample with `/odom_filtered` at the same stamp.
*   **Sim Clock Rate:** Gazebo publishes `/clock` at 10 Hz, so in simulation the EKF publishes `/odom_filtered` and its transform at 10 Hz, not 30.
*   **Keep a PC's Simulation off the Robot:** With host networking and the default domain, a simulation on a PC shares DDS discovery with the robot on the same LAN, so a test's `/cmd_vel` could reach the real robot. Run the PC's container with `ROS_LOCALHOST_ONLY=1`, which `robot.sh` doesn't set.

## 🔧 First Drive Lessons (Added 2026-11-10)

*   **Silent ESP32-S3:** If the bridge connects but gets nothing, reset the board and read what it prints. `boot:0x2 (DOWNLOAD(USB/UART0))` and `waiting for download` mean it started in ROM download mode. On 2026-11-09 every reset through the USB control lines did that, until the USB cable was unplugged for 5 s. esptool still works in that state, which made it a good moment to back up the old firmware.
*   **No Motor Power Looks Like a Dead Wheel:** The ESP32-S3 runs from the Jetson's USB, so it answers and reports a PWM even when the driver's VM has no battery. A non-zero PWM with no motion and `no_counts` means check the motor supply first: since the rebuild of 2026-11-15 to 17, the switch on the right side wall and the motor battery's charge.
*   **A Dead B Channel Zeroes a Quadrature Count:** Counting all 4 edges, each A pulse adds a count and then takes it away when B is stuck, so the total stays at 0 while A toggles. Counting one edge of A instead hides the same fault as a count that never reverses. Check each channel's activity on its own, with the firmware's `d` pin report, before blaming the counter.
*   **Jumper Wires Fail at the Crimp:** Encoder signals carry about a milliamp, so thin wire is fine, but push-on jumpers break inside the crimp and loosen with vibration. The left encoder's green (B) wire had broken that way. Secure them, or use crimped JST-PH cables. Only the motor and battery wires need to be thick (20 to 22 AWG).
*   **Mirrored Motors:** The left motor is mounted mirrored, so its encoder counted backwards and its sign had to flip. Only a direction test, with someone watching which way each wheel turns, settles it.
*   **Encoder Resolution in Tests:** At 1,497 counts per turn and 50 Hz, one count is about 7 mm/s of wheel speed, so speed tolerances in odometry tests must allow a count of rounding.
*   **Madgwick Without a Magnetometer Has No Heading:** In `stateless` mode with `use_mag: false`, its orientation comes from gravity alone, so a flat turn doesn't change its yaw. The EKF fused that yaw and kept its heading within 6° through a 90° hand turn. Fuse the IMU's yaw rate only.
*   **Test the Heading by Hand, Flat:** With the wheels lifted, turning the robot by hand shows what the IMU and EKF do while the wheels say nothing moved. Keep it flat and measure only between two key presses: lifting or tilting it changes what the accelerometer sees, and the filter's output swings with it.

## 🧭 Floor and EKF Lessons (Added 2026-11-10)

*   **Fuse Each Thing Once:** Fusing the wheels' x and y along with their speeds, plus an uncalibrated accelerometer, gave the EKF conflicts it settled by turning its heading, so straight drives read as 15° and 47° turns. For a differential drive, fuse the wheels' vx, vy (always 0, which rules out sideways slides) and vyaw, and the gyro's vyaw.
*   **Try EKF Settings Side by Side:** A second `ekf_node` with `publish_tf: false` and its output remapped, for example to `/odom_filtered_test`, sees the same data as the real one without touching TF or SLAM, so one drive compares both.
*   **Send Enough Decimals:** In steps of 0.01 rad/s, the gyro's offsets of 0.01 to 0.06 rad/s couldn't be measured. The `i` line now sends 4 decimals.
*   **Gyro Offsets Move With Temperature:** Offsets measured after a flash were off by 0.003 rad/s (0.17°/s) about 20 minutes into a ROS run, so fixed constants won't hold them. The firmware now re-learns them whenever the robot stands still.
*   **A Loose Encoder Wire Shows as `no_counts`:** The board then drives that wheel on feed-forward alone. Reseat the connector and rerun `wheel_test.py turns` before trusting the counts again.
*   **The Floor Needs Its Own Feed-Forward:** On the floor the right wheel needed about 46 PWM more than in the air at every speed. Set the values from `hold --on-floor` trims, as in the firmware's first-drive checklist.

## 📡 Robot Check Lessons (Added 2026-11-10)

*   **Check Which Way the Lidar Faces:** Put an object straight ahead of the robot and find it in the scan, comparing the median of several scans before and after. On this robot it showed at +101°, so the lidar's 0° pointed right. SLAM still matched turns, which look the same either way, but read a 31 cm straight drive as 22 cm and a 12.8° turn. Check it again after any work on the robot: by 2026-11-23 the lidar had been remounted facing forward.
*   **One Frame, One Value:** `main.launch.py` publishes the URDF's fixed frames again as static transforms, and TF keeps whichever copy arrives last, so a yaw changed in one place showed after one start and not the next. Change both. `test_configs.py` checks that they match.
*   **No ": " in the URDF:** gazebo_ros2_control passes the whole URDF as a `--param` override, which rcl reads as YAML. A colon and a space, even in a comment, kept `diff_cont` from loading, so the simulated robot had no `/odom`.
*   **A Half-Dead Encoder Curves the Robot:** When one channel of a quadrature encoder drops out, the counts mostly cancel instead of stopping, so the board sees a slow wheel and drives it harder. On the floor the robot curved right while `/odom` claimed a left curve, and the gyro was right. The `d` line's pin counts show it: the dead channel toggles far less than the other.
*   **Wait for Odometry After a Start:** Right after `./robot.sh robot`, a new ROS process took more than 2 s to get `/odom`. A check that drives should wait for odometry and SLAM's pose, and refuse to drive without them.
*   **Stop Before Relaunching:** `./robot.sh sim` and `./robot.sh robot` stop a running stack first and, in mapping mode, save its map over the one `unified_robot_config.yaml` names, `lab_map_v3` since 2026-11-24. When that map isn't wanted, stop or restart the container before relaunching.
*   **Learn Offsets Only When Truly Still:** Stopped motors aren't enough, since a robot pushed by hand or turned slowly reads like an offset. The firmware also waits for still wheel counts, a steady window and a mean near the measured offsets before it learns.
*   **Check Learned Values Against a Direct Reading:** A minute of the old firmware's gyro at rest, read just before flashing, gives the offsets the new firmware should learn. They matched within 0.0002 rad/s.

## 🔌 Rewiring Lessons (Added 2026-11-23)

*   **Measure Encoder Power by Colour:** If no encoder line changes and all four sit high, check the encoders' supply before the signal wires. Blue is + and black is −, so blue against black should read +3.3 V. After a rewiring it read −3.3 V, and both encoders were dead.
*   **This Board's 5V Pin Is Dead on USB:** The ESP32-S3 board is a copy of Espressif's DevKitC with a CH343 on its COM socket. Its 5V pin read 0.2 V on USB with nothing else attached, because these copies pass USB power to that pin only when their IN-OUT pads are bridged. The motor driver's logic supply was on that pin, so the driver stayed in standby while the board reported PWM 247 and no motion. Its VCC, which takes 2.7 to 5.5 V, now comes from 3.3 V.
*   **A Wrong Motor Plug Fools the Speed Loop:** Each 6-pin motor plug carries the motor's leads and its encoder together, so a plug turned round, or the two plugs swapped, moves both at once. The count still follows the request, the board reports no fault, and `/odom` claims what was asked while the robot does something else. Check direction against the robot itself: push it forward on the floor with the motors off and read the counts (left up, right down), and watch each wheel turn.
*   **Check Which Wheel Turns, Then Drive a Turn:** On 2026-11-23 both wheels ran backward on a forward request. That fits both plugs turned round, and equally the two plugs swapped left for right, since the wheels are mirror images. The fix for the first made straight drives go forward and turns go the wrong way, and the robot turned right into a wall when asked to turn left, while `/odom` claimed the left turn. Driving one channel with the wheels lifted showed the board's left channel turning the right wheel. When driving one wheel, note which wheel turns as well as which way, and drive a turn before trusting a fix.
*   **Lifted Drives Overshoot With Floor Tuning:** At 0.1 m/s the floor feed-forward gives 247 and 262 PWM where lifted wheels need 191 and 182, so they run fast for about a second until the trim catches up. Through `/cmd_vel` 30 cm asked read 34.5 cm and 86° read 107°, where the air tuning had read 30.8 cm and 89.9°. With the robot lifted, trust the direction and the steady speed, and measure distance on the floor.

## 🧭 Floor Calibration Lessons (Added 2026-11-23)

*   **Match Scans to Measure the Lidar's Angle:** Fitting each beam's range change as the move's part along that beam ignores the angle of the wall the beam hits, and on the robot it was 9° to 30° off. Searching every yaw for the one that best moves the scan after a straight drive onto the scan before, then matching the two scans point by point (ICP), agreed within 1° over four drives and found known yaws within 0.2° in a simulated room. Use the median of 10 scans before and after, with the robot still.
*   **Don't Move the Robot by Hand While SLAM Runs:** The wheels don't see the robot being carried, and the gyro only sees it turn, so SLAM's next scans disagree with where odometry puts the robot. After the robot was turned by hand, SLAM read a 30.8 cm drive as 13.6 cm and −13°, though the two scans fitted the wheels' answer. Restarted with the robot left alone, it read 30.8 cm. Restart SLAM, or the stack, after moving the robot by hand.
*   **Log the Trim While Holding:** A 3 s floor hold at 0.15 m/s ended with the trims still falling, so the final trim understated how far off the feed-forward was. Logging speed, PWM and trim twice a second shows whether the closed loop has settled. Set the feed-forward from the trims, hold again, and repeat until they stay small.
*   **The Lidar Spins While Its Port Is Closed:** The RPLidar A1's motor runs whenever its USB adapter's DTR line is released, and the CP2102's driver releases it whenever the port closes, so the lidar spun whenever the stack was down. Turning off `hupcl` didn't help, since closing the port still released the line. Holding the port open with DTR set stops the motor, as the lidar driver's `stop_motor` does. `./robot.sh stop` and `./robot.sh lidar-off` start `tools/lidar_motor_off.py` for that, and every launch kills it first so the driver gets the port. After a boot the container is down, so run `./robot.sh lidar-off`.
*   **Score a Pose Against the Scans:** To tell whether SLAM or odometry is wrong, place the scan after a drive where each says the robot went, and count how many of its points land near the scan before. The wheels' pose put 84% within 3 cm, SLAM's 13%.

## 🗺️ Mapping and Nav2 Lessons (Added 2026-11-24)

*   **Tape the Start Before Mapping:** The map's origin is where the robot stood when SLAM started, and AMCL needs its start pose in that frame. If the start wasn't marked, tape the robot where it stands while SLAM still runs and take its pose from SLAM. Put back on that tape later, the robot's scan fitted the map within 2 to 3 cm.
*   **Check a Saved Map's `free_thresh`:** `map_saver_cli` writes unknown cells as 205, which reads as occupancy 0.196, and writes `free_thresh: 0.25`, so the map loads with every unknown cell free and the planner sees unexplored space as open floor. Use 0.196, as Nav2's sample maps do, or save with `--free 0.196`.
*   **Give the Map Saver Time:** slam_toolbox's `save_map` runs `map_saver_cli`, which waits only 2 s for `/map`. On the busy Jetson a new node took about 3 s to find the other nodes, so a save failed while the Web UI said it had worked. Check the files, or run the saver with `-p save_map_timeout:=15.0`. A script that starts a new node should likewise wait for data rather than a fixed time. Mapping mode now keeps Nav2's map saver running, so a save no longer starts a node.
*   **An Answer Isn't a Success:** slam_toolbox's `save_map` answered result 255 when the saver failed, and the Web UI logged "Map saved" for any answer. Read the result a service returns, and check that the files were written.
*   **A Circle Suits a Robot That Turns About Its Axle:** The chassis reaches 0.158 m ahead of the axle and 0.036 m behind it. A polygon footprint would give Nav2 an inscribed radius of about 0.04 m, and plans that hug walls. A 0.19 m circle about the axle holds the robot at every heading as it turns in place.
*   **Nav2 Stops at the Edge of Its Tolerance:** The goal checker succeeds as soon as the robot is inside the tolerance, so expect a stop most of a tolerance short. Set it below the error you can accept.
*   **Clamped Time Steps Bias Speeds Low:** Giving each encoder line at least one period stops speed spikes, but a late tick still lengthens a line's time while nothing shortens one, so the speeds read low, more so under load. Anything that integrates them, like the EKF, falls behind the counts, so compare `/odom_filtered`'s distance with `/odom`'s. The cure is to time a sample where it is taken: the motor board now sends the time it read each line's counts, and speeds from those times stay right however late the host reads the lines.
*   **Publish `/initialpose` More Than Once:** AMCL subscribes to it best effort, and a new node on the busy Jetson takes seconds to be matched, so a pose published once, or as soon as the node starts, can be lost without a word. Wait until AMCL has matched, publish a few times, and check `amcl_pose` or AMCL's `Setting pose` log line.
*   **One Reconnect at a Time:** A WebSocket that fails reports both an error and a close, and a connection you replace still fires its close. If each of those schedules a reconnect, timers pile up and start loops that never end, each one subscribing to everything again. Close a replaced connection without its handlers, keep one reconnect timer, and clear it when it fires. roslib throws on an `error` event nothing listens to, so give the dropped connection an empty `error` handler.
*   **Check the Teleop Limits First:** The Web UI sends Max Linear Velocity and Max Angular Velocity times its sliders, and its defaults gave 0.5 m/s and 1 rad/s.

## 🔌 Motor Board Start-up Lessons (Added 2026-12-03)

*   **Listen Before Launching:** A port that opens says nothing about the firmware. In ROM download mode the board still shows up as `303a:1001` and its port opens, so the bridge logs "Connected to ESP32" and gets nothing, as it did with the cable in the COM socket. The firmware sends `e` and `i` lines every 20 ms without being asked, so a second of silence means it isn't running. Before every hardware launch `robot.sh` listens for that second through `tools/esp32_check.py`, and it doesn't launch without the lines. `./robot.sh esp32-reset` runs the same check alone.
*   **Check Without Resetting:** Opening the port as the bridge does, and sending nothing, doesn't reset the board, and esptool's `--before no_reset --after no_reset` asks the ROM loader without a reset. So the check resets a board only after it was silent and its ROM loader answered, which a running firmware never does. Of the resets, only the watchdog's reads the boot pins again: resets through RTS left the board in download mode on 2026-11-23.
*   **A Reset Can Move the Port:** After the watchdog reset the board drops off USB and comes back. If its old `ttyACM` is still open when it does, it gets the next number, as it did on 2026-11-23, and the container's `/dev`, a copy made when the container started, has no node for it. sysfs still shows it, so the check looks for the board there, and `robot.sh` then restarts the container.

## 🔌 Lidar USB Drop-out Lessons (Added 2026-12-04)

*   **A Held Port Moves Its Board:** The lidar's CP2102 drops off USB now and then: 36 s and 103 s after two boots, and at 21:13 on 2026-12-03, four hours after one, with its motor held still. While a port is open its number stays taken, so the adapter comes back under the next one: `ttyUSB1` while the motor stop held `ttyUSB0`. The motor stop now closes the port as soon as it reads end-of-file. Switched off and on through sysfs's `authorized` 0.3 s apart, about the real drop-out's gap, the adapter came back as `ttyUSB0`.
*   **A Container's /dev Is a Copy:** Docker copies the host's device nodes into a container when it starts, and never again. After the drop-out the container still had the dead `ttyUSB0` and no `ttyUSB1`, so the launch's fallback opened the dead node, and `rplidar_composition` aborted with "buffer overflow detected" (exit −6) rather than saying it couldn't open the port. sysfs is live inside the container, so comparing its `ttyUSB` and `ttyACM` names with `/dev`'s shows a stale copy, and names are enough, since each name has a fixed device number. Hardware launches restart the container when they differ, the launch only takes ports that sysfs still has, and the motor stop makes the lidar's node itself, with sysfs's numbers, as Docker does when a container starts.
*   **FOUND Can Mean a Dead Node:** The audit said `RPLidar: FOUND at /dev/ttyUSB0 (/dev/ttyUSB0)`. The bare port in the brackets, with no USB ID, was the only sign. Meanwhile the motor stop held the dead port, so the lidar probably spun from 21:13 until the next launch.

## 🧪 Test and CI Lessons (Added 2026-12-03)

*   **A Container Hides the Jetson's Release File, Not Its Kernel:** The tests that run `robot.sh`'s stop and launch paths skip on a Jetson, since those paths act on the host's camera server. They looked only for `/etc/nv_tegra_release`, which the robot's container doesn't have, so inside it they ran. A container shares its host's kernel, and L4T's kernel release ends in `-tegra`, so they now check that too.
*   **The Package Template's Copyright Test Skips Itself:** `ros2 pkg create` marks `test_copyright.py` skipped until the sources have a header, and three packages kept that mark. The packages' own files now carry ament_copyright's short MIT header, which points at `LICENSE`, and no copyright test is skipped.
*   **Lint With the Robot's Linters:** Humble's `ament_flake8` package brings flake8 4.0.1 without its plugins (quotes, import order, builtins), as in the robot's image. CI installs the same packages from apt rather than flake8 from pip, so its results match a `colcon test` in the container.
