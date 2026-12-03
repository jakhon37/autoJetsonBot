# Copyright 2026 NODIROV JAKHONGIR
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

import os
import urllib.error
import urllib.request
import yaml
import json
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Shared with the bridge and ./robot.sh, so all of them take the same motor board and lidar ports
from jetson_bot_diffdrive.serial_ports import com_socket_warning, find_esp32_port
from jetson_bot_diffdrive.serial_ports import find_lidar_port as find_cp2102_lidar
from jetson_bot_diffdrive.serial_ports import has_device, lidar_moved_warning


def find_lidar_port():
    port, name = find_cp2102_lidar()  # its CP2102 by name or USB ID, also in the container
    if port:
        return port, name
    # Else the first ttyUSB with a device behind it. The container's /dev is a copy made when it
    # started, and on 2026-12-04 this took a ttyUSB0 whose CP2102 had since come back as
    # ttyUSB1, and the lidar driver died opening it.
    for p in ('/dev/ttyUSB0', '/dev/ttyUSB1'):
        if os.path.exists(p) and has_device(os.path.basename(p)):
            return p, p
    return None, None


def camera_server_health(stream_url):
    """Ask the camera server next to stream_url for its /health line; None if it doesn't answer."""
    health_url = stream_url.rsplit('/', 1)[0] + '/health'
    try:
        with urllib.request.urlopen(health_url, timeout=1.0) as resp:
            return resp.read(200).decode('ascii', 'replace').strip()
    except urllib.error.HTTPError as exc:
        return f'answers, no /health: HTTP {exc.code}'  # another MJPEG server, an ESP32-CAM say
    except Exception:
        return None


def launch_setup(context, *args, **kwargs):
    pkg_bringup = get_package_share_directory('jetson_bot_bringup')
    pkg_description = get_package_share_directory('jetson_bot_description')
    pkg_navigation = get_package_share_directory('jetson_bot_navigation')
    pkg_slam = get_package_share_directory('jetson_bot_slam')
    pkg_gui = get_package_share_directory('jetson_bot_gui')

    # Humble vs Foxy: controller spawner name, slam_toolbox launch arg, Nav2 YAML.
    ros_distro = os.environ.get('ROS_DISTRO', 'humble')
    is_foxy = ros_distro == 'foxy'
    spawner_exec = 'spawner.py' if is_foxy else 'spawner'
    slam_params_arg = 'params_file' if is_foxy else 'slam_params_file'
    nav2_params_name = 'nav2_params.yaml' if is_foxy else 'nav2_params_humble.yaml'
    print(f"[bringup] ROS_DISTRO={ros_distro} spawner={spawner_exec} nav2={nav2_params_name}")

    # 1. Load Unified Config
    config_path = os.path.join(pkg_bringup, 'config', 'unified_robot_config.yaml')

    # Defaults
    use_sim = True
    mode = 'mapping'
    viz = True
    headless = False
    use_sim_time = True
    map_name = 'lab_map'
    map_dir = '/autonomous_ROS/maps'  # Hardware + sim friendly persistent location
    gazebo_world = 'lab.world'
    rviz_config_file = 'default.rviz'
    spawn_x = 0.0
    spawn_y = 0.0
    spawn_z = 0.06
    spawn_yaw = 0.0

    if os.path.exists(config_path):
        try:
            with open(config_path, 'r') as f:
                data = yaml.safe_load(f)
                if 'global' in data and 'ros__parameters' in data['global']:
                    params = data['global']['ros__parameters']
                    use_sim = params.get('use_sim', use_sim)
                    mode = params.get('mode', mode)
                    viz = params.get('viz', viz)
                    headless = params.get('headless', headless)
                    use_sim_time = params.get('use_sim_time', use_sim_time)
                    map_name = params.get('map_name', map_name)
                    map_dir = params.get('map_dir', map_dir)
                    gazebo_world = params.get('gazebo_world', gazebo_world)
                    rviz_config_file = params.get('rviz_config', rviz_config_file)
                    spawn_x = params.get('spawn_x', spawn_x)
                    spawn_y = params.get('spawn_y', spawn_y)
                    spawn_z = params.get('spawn_z', spawn_z)
                    spawn_yaw = params.get('spawn_yaw', spawn_yaw)
        except Exception as e:
            print(f"Warning: Failed to load unified config: {e}")

    # Override with CLI arguments if provided
    cli_use_sim = LaunchConfiguration('sim', default='').perform(context)
    cli_mode = LaunchConfiguration('mode', default='').perform(context)
    cli_viz = LaunchConfiguration('viz', default='').perform(context)
    cli_headless = LaunchConfiguration('headless', default='').perform(context)
    cli_x = LaunchConfiguration('x', default='').perform(context)
    cli_y = LaunchConfiguration('y', default='').perform(context)
    cli_z = LaunchConfiguration('z', default='').perform(context)
    cli_yaw = LaunchConfiguration('yaw', default='').perform(context)

    # Final variables to use (CLI takes precedence over YAML)
    final_use_sim = (cli_use_sim.lower() == 'true') if cli_use_sim != '' else use_sim
    final_mode = cli_mode if cli_mode != '' else mode
    final_viz = (cli_viz.lower() == 'true') if cli_viz != '' else viz
    final_headless = (cli_headless.lower() == 'true') if cli_headless != '' else headless
    if cli_x != '':
        spawn_x = float(cli_x)
    if cli_y != '':
        spawn_y = float(cli_y)
    if cli_z != '':
        spawn_z = float(cli_z)
    if cli_yaw != '':
        spawn_yaw = float(cli_yaw)

    # Choose appropriate rviz config based on mode
    if final_mode == 'mapping':
        rviz_config_file = 'lab_slam.rviz'
    # else keep loaded from yaml (e.g. default_nav2.rviz for navigation)

    # Map full path
    os.makedirs(map_dir, exist_ok=True)
    final_map_path = os.path.join(map_dir, f"{map_name}.yaml")

    # Export config for Web UI
    web_config = {
        'use_sim': final_use_sim,
        'mode': final_mode,
        'viz': final_viz,
        'headless': final_headless,
        'map_name': map_name,
        'map_dir': map_dir,
        'gazebo_world': gazebo_world,
        'rviz_config': rviz_config_file
    }

    # Try to write to both share and src (for persistence if symlinked)
    web_config_paths = [
        os.path.join(pkg_gui, 'web', 'config.json'),
        os.path.join(pkg_gui, '..', '..', '..', '..', 'src', 'jetson_bot_gui', 'web',
                     'config.json')
    ]

    for p in web_config_paths:
        try:
            os.makedirs(os.path.dirname(p), exist_ok=True)
            with open(p, 'w') as f:
                json.dump(web_config, f, indent=2)
        except Exception:
            pass

    entities = []

    # 2. Physical Model (Always)
    entities.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(pkg_description, 'launch', 'description.launch.py')]),
        launch_arguments={'sim_mode': 'true' if final_use_sim else 'false'}.items()
    ))

    # Explicit static TF broadcasters for the full fixed chain from URDF.
    # rsp SHOULD publish these from robot.xacro + lidar.xacro, but in practice (use_sim_time,
    # launch timing, docker Gazebo clock, message filters in slam/rviz) the frames can be
    # "Unknown" causing all laser drops and "no transform" for robot model.
    # We publish the chain explicitly + early (0-stamp statics) so TF is always resolvable:
    # base_footprint -> base_link (0.056) -> chassis -> laser_frame (0.064,0,0.154, yaw 0)
    # This makes slam receive scans and rviz show robot + map.
    # Each must equal its URDF joint: TF keeps whichever copy arrives last (test_configs checks).
    for args, nm in [
        (['0', '0', '0.056', '0', '0', '0', 'base_footprint', 'base_link'],
         'base_link_broadcaster'),
        (['0', '0', '0', '0', '0', '0', 'base_link', 'chassis'], 'chassis_broadcaster'),
        (['0.064', '0', '0.154', '0', '0', '0', 'chassis', 'laser_frame'],
         'laser_frame_broadcaster'),
    ]:
        entities.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=nm,
            arguments=args,
            parameters=[{'use_sim_time': final_use_sim}],
            output='screen'
        ))

    # 3. Hardware vs Simulation Logic
    hardware_active = False
    if final_use_sim:
        try:
            get_package_share_directory('gazebo_ros')
        except Exception as exc:
            raise RuntimeError(
                "gazebo_ros is not installed. Humble Gazebo Classic debs are "
                "not published on arm64. Use ./robot.sh robot for hardware, "
                "or build/run the image on amd64 for simulation."
            ) from exc
        hardware_active = True  # Simulation always counts as active
        # --- GAZEBO STACK ---
        entities.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource([os.path.join(
                get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
            launch_arguments={
                'world': os.path.join(pkg_bringup, 'worlds', gazebo_world),
                'gui': 'false' if final_headless else 'true'
            }.items()
        ))

        # Spawn Entity (Delayed) — respects unified config spawn pose
        entities.append(TimerAction(period=5.0, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                arguments=[
                    '-topic', 'robot_description',
                    '-entity', 'jetson_bot',
                    '-x', str(spawn_x),
                    '-y', str(spawn_y),
                    '-z', str(spawn_z),
                    '-Y', str(spawn_yaw)
                ],
                output='screen'
            )
        ]))

        # Controllers (Delayed)
        entities.append(TimerAction(period=90.0, actions=[
            Node(package="controller_manager", executable=spawner_exec, arguments=["diff_cont"]),
            Node(package="controller_manager", executable=spawner_exec, arguments=["joint_broad"])
        ]))

        # EKF in sim too: fuses gazebo odom + imu into /odom_filtered
        # This makes slam (and nav) consistent with hardware path (uses filtered odom)
        # Gazebo imu published on /imu (remapped in urdf), odom on /odom
        entities.append(TimerAction(period=15.0, actions=[
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                parameters=[
                    os.path.join(pkg_bringup, 'config', 'ekf.yaml'),
                    {'use_sim_time': True, 'imu0': '/imu'}
                ],
                remappings=[('/odometry/filtered', '/odom_filtered')]
            )
        ]))
    else:
        # --- REAL HARDWARE STACK ---
        print("\n" + "="*50)
        print("🔍 HARDWARE AUDIT STARTING...")

        # 1. IMU Bridge & Filter
        entities.append(Node(
            package='jetson_bot_imu',
            executable='imu_bridge_node',
            output='screen',
            parameters=[{'use_sim_time': False}]
        ))

        # Madgwick Filter to convert raw IMU -> Orientation
        entities.append(Node(
            package='imu_filter_madgwick',
            executable='imu_filter_madgwick_node',
            name='imu_filter',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'stateless': True,
                'use_mag': False,
                'publish_tf': False,
                'world_frame': 'enu',
                'fixed_frame': 'odom'
            }],
            remappings=[
                ('/imu/data_raw', '/imu/data_raw'),
                ('/imu/data', '/imu/data')
            ]
        ))

        # 2. EKF Sensor Fusion
        entities.append(Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[os.path.join(pkg_bringup, 'config', 'ekf.yaml'), {'use_sim_time': False}],
            remappings=[('/odometry/filtered', '/odom_filtered')]
        ))

        # NOTE: imu_link TF is provided by robot_state_publisher from URDF (imu.xacro joint).
        # No explicit static publisher to avoid TF_REPEATED_DATA warnings.
        # EKF uses the TF tree (footprint -> base_link -> imu_link) for lever arm.

        # 3. Python Serial Bridge. The port is found by USB ID, since ttyACM numbers change after
        # an ESP32 reset and both of the board's sockets show up as ttyACM.
        motor_port, motor_id, motor_socket = find_esp32_port()
        if motor_port:
            hardware_active = True
            entities.append(Node(
                package='jetson_bot_diffdrive',
                executable='diffdrive_node',
                output='screen',
                parameters=[{
                    'use_sim_time': False,
                    'port': motor_port,
                    'baud': 115200,
                    'wheel_separation': 0.212,  # Manual Measurement
                    'wheel_radius': 0.034,
                    'encoder_cpr': 1497,  # Hand test, 2026-11-10: 4 edges x 11 pulses x 34:1
                    'publish_tf': False  # Disable for EKF compatibility
                }]
            ))
            if motor_socket == 'com':
                print("⚠️  [HARDWARE WARNING] Motor Bridge: "
                      + com_socket_warning(motor_port, motor_id))
            else:
                print(f"✅ [HARDWARE] Motor Bridge: FOUND at {motor_port} ({motor_id})")
        else:
            print("❌ [HARDWARE ERROR] Motor ESP32 serial port NOT FOUND. "
                  "Connect its native USB socket (not COM).")

        # 3. RPLidar A1 (CP2102 by-id, not a hardcoded ttyUSB that can collide)
        lidar_port, lidar_id = find_lidar_port()
        if lidar_port:
            hardware_active = True
            entities.append(Node(
                package='rplidar_ros',
                executable='rplidar_composition',
                output='screen',
                parameters=[{
                    'channel_type': 'serial',
                    'serial_port': lidar_port,
                    'serial_baudrate': 115200,
                    'frame_id': 'laser_frame',
                    'inverted': False,
                    'angle_compensate': True,
                    'scan_mode': 'Standard'  # Force standard mode for A1
                }]
            ))
            print(f"✅ [HARDWARE] RPLidar: FOUND at {lidar_port} ({lidar_id})")
        else:
            moved = lidar_moved_warning()
            if moved:
                print(f"❌ [HARDWARE ERROR] RPLidar: {moved}")
            else:
                print("❌ [HARDWARE ERROR] Lidar serial port NOT FOUND. Connect RPLidar via USB.")

        # 4. CSI camera. Argus, NVIDIA's camera stack, runs on the Jetson host and isn't in this
        # container. So robot.sh starts tools/csi_camera_server.py on the host, and this node turns
        # its MJPEG stream into /camera/image_raw (what the Web UI shows) and
        # /camera/image_raw/compressed. camera_url:='' leaves the camera out.
        camera_url = LaunchConfiguration('camera_url').perform(context)
        if camera_url:
            entities.append(Node(
                package='jetson_bot_camera',
                executable='mjpeg_camera_node',
                output='screen',
                parameters=[{'url': camera_url, 'frame_id': 'camera_optical_link'}]
            ))
            health = camera_server_health(camera_url)
            if health:
                print(f"✅ [HARDWARE] Camera: stream at {camera_url} ({health})")
            else:
                print(f"❌ [HARDWARE] Camera stream not answering at {camera_url}. robot.sh starts "
                      "it when the Jetson has /dev/video0, which a CSI camera only gets at boot. "
                      "The camera node keeps retrying.")

        if not hardware_active:
            print("🛑 [FATAL WARNING] No critical sensors found. "
                  "SLAM/Navigation will be DISABLED to prevent crash.")
            print("🚀 [INFO] Web UI and Telemetry will remain active for debugging.")

        if final_mode == 'mapping' and not final_use_sim:
            print("💡 [HARDWARE MAPPING] Use Web UI 'Save Map' (or ./robot.sh map2nav) "
                  "before switching to navigation.")
            print("   Maps go to map_dir (default /autonomous_ROS/maps). "
                  "Always ./robot.sh build after yaml edits.")

        print("="*50 + "\n")

    # 4. Global Infrastructure
    entities.append(Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        parameters=[{
            'use_sim_time': final_use_sim,
            'address': '0.0.0.0',
            'port': 9090,
        }],
        output='screen'
    ))

    entities.append(Node(
        package='jetson_bot_gui',
        executable='web_server',
        parameters=[{'port': 8000}],
        output='screen'
    ))

    entities.append(Node(
        package='jetson_bot_gui',
        executable='telemetry_node',
        parameters=[{'use_sim_time': final_use_sim}],
        output='screen'
    ))

    # Camera MJPEG stream — serves /camera/image_raw on port 8080
    # Guarded: skip gracefully if web_video_server is not installed
    try:
        get_package_share_directory('web_video_server')
        entities.append(Node(
            package='web_video_server',
            executable='web_video_server',
            parameters=[{'port': 8080}],
            output='screen'
        ))
    except Exception:
        print("Warning: web_video_server not found — camera stream disabled.")

    # 5. Activity (Mapping vs Navigation)
    if hardware_active:
        if final_mode == 'mapping':
            entities.append(TimerAction(period=120.0 if final_use_sim else 2.0, actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource([os.path.join(
                        get_package_share_directory('slam_toolbox'), 'launch',
                        'online_async_launch.py')]),
                    launch_arguments={
                        'use_sim_time': 'true' if final_use_sim else 'false',
                        slam_params_arg: os.path.join(pkg_slam, 'config', 'mapper_params.yaml')
                    }.items()
                ),
                # Nav2's map saver, running while mapping: the Web UI's Save Map and robot.sh
                # call its /map_saver/save_map. slam_toolbox's own save_map starts a new
                # map_saver_cli for each save, which gets 2 s to find /map and writes
                # free_thresh 0.25; on the busy Jetson the first took about 3 s and failed.
                # Its settings are in the Nav2 file's map_saver section.
                Node(
                    package='nav2_map_server',
                    executable='map_saver_server',
                    name='map_saver',
                    output='screen',
                    parameters=[os.path.join(pkg_navigation, 'config', nav2_params_name),
                                {'use_sim_time': final_use_sim}]
                ),
                # It only starts the saver. A save waiting for /map holds the saver for up to
                # its 15 s, with no bond heartbeats, and with a bond this manager took it down
                # 4 s in and brought it back after the save (Gazebo, 2026-11-24).
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_map_saver',
                    output='screen',
                    parameters=[{'use_sim_time': final_use_sim,
                                 'autostart': True,
                                 'bond_timeout': 0.0,
                                 'node_names': ['map_saver']}]
                ),
            ]))
        else:
            entities.append(TimerAction(period=120.0 if final_use_sim else 2.0, actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource([os.path.join(
                        get_package_share_directory('nav2_bringup'), 'launch',
                        'bringup_launch.py')]),
                    launch_arguments={
                        'use_sim_time': 'true' if final_use_sim else 'false',
                        'params_file': os.path.join(pkg_navigation, 'config', nav2_params_name),
                        'map': final_map_path
                    }.items()
                )
            ]))

    # 6. Visualization (RViz2)
    if final_viz:
        # Try to find the specific rviz config
        rviz_config = os.path.join(pkg_bringup, 'config', rviz_config_file)

        # Fallback to lab_slam.rviz if not found
        if not os.path.exists(rviz_config):
            rviz_config = os.path.join(pkg_bringup, 'config', 'default.rviz')

        # Absolute fallback for container environment
        if not os.path.exists(rviz_config):
            rviz_config = ("/autonomous_ROS/install/jetson_bot_bringup/share/jetson_bot_bringup/"
                           "config/default.rviz")

        entities.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': final_use_sim}],
            output='screen'
        ))

    return entities


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='', description='Use simulation (true/false)'),
        DeclareLaunchArgument('mode', default_value='', description='mapping or navigation'),
        DeclareLaunchArgument('viz', default_value='', description='Open RViz (true/false)'),
        DeclareLaunchArgument('headless', default_value='',
                              description='Gazebo GUI off (true/false)'),
        DeclareLaunchArgument('x', default_value='', description='Spawn X position'),
        DeclareLaunchArgument('y', default_value='', description='Spawn Y position'),
        DeclareLaunchArgument('z', default_value='', description='Spawn Z position'),
        DeclareLaunchArgument('yaw', default_value='', description='Spawn yaw (radians)'),
        DeclareLaunchArgument('camera_url', default_value='http://127.0.0.1:8091/stream',
                              description='Hardware camera MJPEG stream; empty leaves it out'),
        OpaqueFunction(function=launch_setup)
    ])
