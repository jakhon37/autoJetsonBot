#!/bin/bash
# Autonomous Jetson Robot - Control Script
# Usage: ./robot.sh [command]

set -e
trap 'echo -e "\033[0;31m[ERROR]\033[0m Script exited unexpectedly at line $LINENO" >&2' ERR

# Colors
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m'

# Configuration — default is Humble. Override with ROS_DISTRO=foxy ./robot.sh ...
ROS_DISTRO="${ROS_DISTRO:-humble}"
CONTAINER_NAME="${CONTAINER_NAME:-auto_ros_${ROS_DISTRO}}"
IMAGE_NAME="${IMAGE_NAME:-auto_ros:${ROS_DISTRO}}"
DOCKERFILE="Dockerfile.${ROS_DISTRO}"
ROS_SETUP="/opt/ros/${ROS_DISTRO}/setup.bash"
# Not 5900: on the Jetson GNOME's own screen sharing (vino-server) holds it, and the container
# shares the host's network.
VNC_PORT="${VNC_PORT:-5901}"
VNC_RESOLUTION=${VNC_RESOLUTION:-"1920x1080x24"}
XVFB_DISPLAY=":99"
XVFB_AUTH="/tmp/xvfb99.auth"
# CSI camera, read on the Jetson host by tools/csi_camera_server.py (see start_camera_server)
CAMERA_PORT="${CAMERA_PORT:-8091}"
CAMERA_PID_FILE="/tmp/autojetsonbot_camera_server.pid"
CAMERA_LOG="/tmp/autojetsonbot_camera_server.log"

log_info()    { echo -e "${BLUE}[INFO]${NC} $1"; }
log_success() { echo -e "${GREEN}[SUCCESS]${NC} $1"; }
log_warn()    { echo -e "${YELLOW}[WARN]${NC} $1"; }
log_error()   { echo -e "${RED}[ERROR]${NC} $1"; }

show_help() {
    cat << 'EOH'
Autonomous Jetson Robot Control

USAGE:
    ./robot.sh [COMMAND] [ARGS...]

CORE COMMANDS:
    up          Start system using config file defaults (YAML)
    sim         Force Simulation Mode (sim:=true viz:=true)
    robot       Force Hardware Mode (sim:=false viz:=false)
    nav         Force Navigation Mode (saves the map first if mapping, and stays mapping if that fails)
    map2nav     Save current map (if mapping) + switch to Nav2 (recommended for hardware)
    save-map    Save SLAM's map now, as the config's map_name, or as NAME: ./robot.sh save-map NAME
    stop        Stop all robot processes, clean up ports and stop the lidar's motor (saves the map first if mapping)
    stop f      Restart the container first: stops without saving the map
    camera-color  Measure the camera's colour shading: cover the lens with white paper first
    lidar-off   Stop the lidar's motor while the stack is down, for example after a boot
    esp32-reset Check that the motor board talks, and wake it if it's silent in its ROM download
                mode. Every hardware launch does this first. The stack must be down.

UTILITY COMMANDS:
    image       Build the Docker image (Humble by default)
    build       Build the modular workspace (jetson_bot_*)
    auto        Install missing dependencies and build
    status      Show container, serial port and node health
    remote      Print URLs + SSH tunnel command for your PC browser
    watch       Auto-refresh status every 10s
    logs        Tail the live ROS launch log (/tmp/sim.log)
    shell       Enter container (or run command: ./robot.sh shell "ls")
    verify      Run EKF/fusion + basic health checks (inside Docker)
    clean       Delete build, install, and log folders
    help        Show this help

ENVIRONMENT:
    ROS_DISTRO  humble (default) or foxy
    Example:    ROS_DISTRO=foxy ./robot.sh image && ROS_DISTRO=foxy ./robot.sh sim
    CAMERA_FLIP    0 (default) none, 1 rotate 90 deg left, 2 rotate 180 deg, 3 rotate 90 deg right
    CAMERA_WIDTH, CAMERA_HEIGHT, CAMERA_FPS   820, 616 and 15 by default (full field of view)
    Example:    CAMERA_FLIP=2 ./robot.sh robot
    ESP32_CHECK    1 (default) checks the motor board before a hardware launch, 0 launches without
                   it, for example to try the lidar alone
    VNC_PORT       5901 (default), the port of the VNC view of RViz and Gazebo

EXAMPLES:
    ./robot.sh image           # docker build -f Dockerfile.humble -t auto_ros:humble
    ./robot.sh sim
    ./robot.sh sim mode:=navigation
    ./robot.sh up
    ./robot.sh nav
    ./robot.sh map2nav          # save map + switch to nav (real hardware friendly)
    ./robot.sh save-map lab_map_v4   # save the map as maps/lab_map_v4, and keep mapping
    ./robot.sh sim x:=0.5 y:=0 z:=0.06 yaw:=0.0   # spawn pose (passed to launch)
EOH
}

# ── Container lifecycle ───────────────────────────────────────────────────────

build_image() {
    if [ ! -f "$DOCKERFILE" ]; then
        log_error "Missing $DOCKERFILE (ROS_DISTRO=${ROS_DISTRO})"
        exit 1
    fi
    log_info "Building ${IMAGE_NAME} from ${DOCKERFILE}..."
    docker build -f "$DOCKERFILE" -t "$IMAGE_NAME" .
    log_success "Image ${IMAGE_NAME} ready."
}

check_container() {
    if ! docker image inspect "$IMAGE_NAME" >/dev/null 2>&1; then
        log_error "Image $IMAGE_NAME not found. Run: ./robot.sh image"
        exit 1
    fi

    if ! docker ps -a | grep -q "$CONTAINER_NAME"; then
        log_warn "Container $CONTAINER_NAME does not exist. Attempting basic creation..."
        docker run -d \
            --name "$CONTAINER_NAME" \
            --network host \
            -v "$(pwd)":/autonomous_ROS \
            -e "ROS_DISTRO=${ROS_DISTRO}" \
            --privileged \
            "$IMAGE_NAME" \
            bash -c "while true; do sleep 3600; done" || {
                log_error "Create failed. Run: ./robot.sh image"
                exit 1
            }
        sleep 3
    fi

    if ! docker ps | grep -q "$CONTAINER_NAME"; then
        log_info "Container $CONTAINER_NAME is stopped — starting..."
        docker start "$CONTAINER_NAME"
        sleep 2
    fi
}

# ── Build ─────────────────────────────────────────────────────────────────────

build_workspace() {
    log_info "Building modular workspace for ROS 2 ${ROS_DISTRO}..."
    if [ -f install/setup.bash ] && ! grep -q "/opt/ros/${ROS_DISTRO}" install/setup.bash 2>/dev/null; then
        log_warn "Existing install/ does not match ${ROS_DISTRO}. Run: ./robot.sh clean && ./robot.sh build"
    fi
    check_container
    docker exec "$CONTAINER_NAME" bash -c "
        cd /autonomous_ROS &&
        source ${ROS_SETUP} &&
        colcon build --symlink-install --continue-on-error
    "
}

# ── Dependencies ──────────────────────────────────────────────────────────────

install_deps() {
    log_info "Checking for missing dependencies..."
    check_container
    
    # 1. web_video_server
    if ! docker exec "$CONTAINER_NAME" bash -c "source ${ROS_SETUP} && ros2 pkg list 2>/dev/null" | grep -q web_video_server; then
        log_warn "web_video_server not found. Installing..."
        docker exec "$CONTAINER_NAME" apt-get update
        docker exec "$CONTAINER_NAME" apt-get install -y ros-${ROS_DISTRO}-web-video-server
        log_success "web_video_server installed."
    else
        log_success "web_video_server is already installed."
    fi
    
    log_success "All dependencies verified."
}

# ── Launch Logic ──────────────────────────────────────────────────────────────

_launch() {
    local EXTRA_ARGS="$*"
    log_info "Launching Robot System with: ${EXTRA_ARGS:-"YAML Defaults"}"
    check_container
    if ! launch_uses_sim "$EXTRA_ARGS"; then
        refresh_serial_ports
        local board_rc=0
        if [[ "${ESP32_CHECK:-1}" == "0" ]]; then
            log_warn "Motor board not checked (ESP32_CHECK=0)."
        else
            check_motor_board || board_rc=$?
        fi
        if [[ $board_rc -ne 0 ]]; then
            log_error "Not launching: without the motor board's lines there would be no wheel or IMU data. ESP32_CHECK=0 in front of the command launches anyway."
            stop_lidar_motor  # the stop before this freed it, so it would spin
            exit 1
        fi
    fi
    if [[ " ${EXTRA_ARGS} " != *" sim:=true "* ]]; then
        start_camera_server
    fi

    # Infrastructure
    start_virtual_display
    start_vnc_server
    
    # X11 Auth Fix
    docker exec "$CONTAINER_NAME" bash -c "DISPLAY=${XVFB_DISPLAY} XAUTHORITY=${XVFB_AUTH} xhost +local: >/dev/null 2>&1 || true"
    
    start_openbox

    # Launch ROS Stack
    docker exec -d \
        -e DISPLAY="${XVFB_DISPLAY}" \
        -e XAUTHORITY="${XVFB_AUTH}" \
        -e QT_X11_NO_MITSHM=1 \
        -e LIBGL_ALWAYS_SOFTWARE=1 \
        -e GALLIUM_DRIVER=softpipe \
        "$CONTAINER_NAME" bash -c "
            cd /autonomous_ROS &&
            source ${ROS_SETUP} &&
            source install/setup.bash 2>/dev/null || true &&
            nohup ros2 launch jetson_bot_bringup main.launch.py ${EXTRA_ARGS} > /tmp/sim.log 2>&1
        "

    log_success "System is booting."
    print_remote_access
}

# ── Infrastructure Helpers ────────────────────────────────────────────────────

start_virtual_display() {
    docker exec "$CONTAINER_NAME" bash -c "pgrep -f 'Xvfb ${XVFB_DISPLAY}'" &>/dev/null && return
    log_info "Starting virtual framebuffer (${XVFB_DISPLAY})..."
    
    docker exec "$CONTAINER_NAME" bash -c "
        rm -f /tmp/.X${XVFB_DISPLAY#:}-lock
        touch ${XVFB_AUTH}
        if command -v xauth >/dev/null; then
            COOKIE=\$(mcookie 2>/dev/null || head -c 16 /dev/urandom | od -An -tx1 | tr -d ' \n' 2>/dev/null || echo '00000000000000000000000000000000')
            xauth -f ${XVFB_AUTH} add ${XVFB_DISPLAY} . \$COOKIE 2>/dev/null || true
        fi
    " || true

    docker exec -d "$CONTAINER_NAME" bash -c "Xvfb ${XVFB_DISPLAY} -screen 0 ${VNC_RESOLUTION} -auth ${XVFB_AUTH} > /tmp/xvfb.log 2>&1"
    sleep 1
}

start_vnc_server() {
    docker exec "$CONTAINER_NAME" bash -c "pgrep x11vnc" &>/dev/null && return
    # The container shares the host's network, so this sees the host's listeners too. x11vnc
    # itself only logs "could not obtain listening port" when the port is taken.
    if docker exec "$CONTAINER_NAME" ss -Hltn "sport = :${VNC_PORT}" 2>/dev/null | grep -q .; then
        log_warn "VNC: port ${VNC_PORT} is taken by another program, so there is no VNC view. Pick a free one: VNC_PORT=<port> ./robot.sh ..."
        return 0
    fi
    log_info "Starting VNC server on port ${VNC_PORT}..."
    docker exec -d "$CONTAINER_NAME" bash -c "x11vnc -display ${XVFB_DISPLAY} -auth ${XVFB_AUTH} -nopw -forever -shared -listen 0.0.0.0 -rfbport ${VNC_PORT} > /tmp/x11vnc.log 2>&1"
}

start_openbox() {
    docker exec "$CONTAINER_NAME" bash -c "pgrep openbox" &>/dev/null && return
    log_info "Starting Openbox window manager..."
    docker exec -d \
        -e DISPLAY="${XVFB_DISPLAY}" \
        -e XAUTHORITY="${XVFB_AUTH}" \
        "$CONTAINER_NAME" openbox --sm-disable
}

# ── Utility Commands ──────────────────────────────────────────────────────────

# The CSI camera is read on the Jetson host: Argus, NVIDIA's camera stack, isn't in the container.
# The ROS node jetson_bot_camera/mjpeg_camera_node reads this server's stream on 127.0.0.1.
camera_server_running() {
    local pid
    pid=$(cat "$CAMERA_PID_FILE" 2>/dev/null) || return 1
    [ -n "$pid" ] && grep -q csi_camera_server "/proc/$pid/cmdline" 2>/dev/null
}

start_camera_server() {
    if [ ! -e /etc/nv_tegra_release ]; then
        return 0  # not a Jetson, so no Argus camera
    fi
    if [ ! -e /dev/video0 ]; then
        log_warn "No /dev/video0, so no camera stream. A CSI camera is only detected at boot: reseat its ribbon with the power off, then boot."
        return 0
    fi
    if camera_server_running; then
        log_info "Camera server already running (pid $(cat "$CAMERA_PID_FILE"))."
        return 0
    fi
    log_info "Starting the CSI camera server on 127.0.0.1:${CAMERA_PORT} (log: ${CAMERA_LOG})..."
    rm -f "$CAMERA_PID_FILE"
    # Started from a subshell, so it isn't this shell's child: a shell can wait on its children
    # when it exits, which would hold up this script (and an SSH session running it).
    # The server writes its own pid file.
    ( setsid nohup python3 "$(pwd)/tools/csi_camera_server.py" --port "$CAMERA_PORT" \
        --width "${CAMERA_WIDTH:-820}" --height "${CAMERA_HEIGHT:-616}" \
        --fps "${CAMERA_FPS:-15}" --flip "${CAMERA_FLIP:-0}" --pid-file "$CAMERA_PID_FILE" \
        --color-map "$(pwd)/tools/camera_color_shading.json" \
        > "$CAMERA_LOG" 2>&1 < /dev/null & )
    for _ in $(seq 1 25); do
        camera_server_running && return 0
        sleep 0.2
    done
    log_warn "The camera server didn't start; see ${CAMERA_LOG}"
}

# Measure the camera's colour shading with white paper over the lens; the server saves it to
# tools/camera_color_shading.json and uses it from then on.
calibrate_camera_color() {
    if ! camera_server_running; then
        log_error "The camera server isn't running. Start the robot first: ./robot.sh robot"
        exit 1
    fi
    log_info "Measuring the camera's colour shading. White paper must cover the whole lens..."
    curl -s -m 30 "http://127.0.0.1:${CAMERA_PORT}/calibrate" || log_error "The camera server didn't answer."
}

stop_camera_server() {
    if camera_server_running; then
        local pid
        pid=$(cat "$CAMERA_PID_FILE")
        kill "$pid" 2>/dev/null || true
        # Wait until it has released the camera, or the next start can't open it.
        for _ in $(seq 1 40); do
            [ -e "/proc/$pid" ] || break
            sleep 0.2
        done
        log_info "Camera server stopped."
    fi
    rm -f "$CAMERA_PID_FILE"
}

# The RPLidar A1's motor runs whenever its USB adapter's DTR line is released, and the CP2102's
# driver releases it whenever the port closes, so the lidar spun whenever the stack was down.
# tools/lidar_motor_off.py holds the port open with DTR set, which stops the motor. It's on
# stop_robot's list, so every launch kills it first and the lidar driver gets the port.
stop_lidar_motor() {
    if ! docker ps --format '{{.Names}}' | grep -q "^$CONTAINER_NAME$"; then
        log_warn "Lidar motor: the container is down, so it can't be stopped. Run: ./robot.sh lidar-off"
        return 0
    fi
    if docker exec "$CONTAINER_NAME" pgrep -f lidar_motor_off.py >/dev/null 2>&1; then
        log_info "Lidar motor: already stopped."
        return 0
    fi
    docker exec -d "$CONTAINER_NAME" bash -c \
        "python3 /autonomous_ROS/tools/lidar_motor_off.py > /tmp/lidar_motor_off.log 2>&1"
    sleep 1
    docker exec "$CONTAINER_NAME" head -3 /tmp/lidar_motor_off.log 2>/dev/null || true
}

# Whether a launch with these arguments simulates, by main.launch.py's rule: the last sim:= if
# there is one, or else use_sim in unified_robot_config.yaml, which counts as true when unreadable.
launch_uses_sim() {
    local words word value=""
    read -ra words <<< "$1"
    for word in "${words[@]}"; do
        if [[ "$word" == sim:=* ]]; then
            value="${word#sim:=}"
        fi
    done
    if [[ -n "$value" ]]; then
        [[ "${value,,}" == "true" ]]
        return
    fi
    docker exec -i "$CONTAINER_NAME" python3 - <<'PY'
import sys
import yaml
try:
    with open('/autonomous_ROS/src/jetson_bot_bringup/config/unified_robot_config.yaml') as f:
        use_sim = yaml.safe_load(f)['global']['ros__parameters'].get('use_sim', True)
except Exception:
    use_sim = True
sys.exit(0 if use_sim else 1)
PY
}

# The ESP32-S3 motor board has come up silent in its ROM download mode after power-ups, and a
# launch then gets no wheel or IMU data. tools/esp32_check.py listens to it for a second, sending
# nothing. When it hears nothing, it confirms download mode and wakes the board with esptool's
# watchdog reset, which writes nothing to the board. If the board comes back on a port the
# container has no device node for, the container is restarted once and the board checked again.
# Returns the check's exit status, 0 when the board talks.
MOTOR_BOARD_RESTARTED=0
check_motor_board() {
    local rc=0
    docker exec "$CONTAINER_NAME" python3 /autonomous_ROS/tools/esp32_check.py --recover || rc=$?
    if [[ $rc -eq 3 ]]; then
        log_info "Restarting the container, so it sees the motor board's port..."
        docker restart "$CONTAINER_NAME" >/dev/null
        sleep 2
        MOTOR_BOARD_RESTARTED=1
        rc=0
        docker exec "$CONTAINER_NAME" python3 /autonomous_ROS/tools/esp32_check.py --recover || rc=$?
    fi
    return $rc
}

# The container's /dev is a copy made when it started. A USB serial board that drops off USB while
# its port is open comes back under the next free name, which the copy lacks, and the old name
# stays in the copy with nothing behind it. At 21:13 on 2026-12-03 the lidar came back as ttyUSB1
# while its holder had ttyUSB0, and the next launch's lidar driver died on the dead ttyUSB0.
# tools/serial_ports_check.py compares the copy with the kernel's ports, and when they differ the
# container is restarted, which copies /dev again. That ends whatever runs in the container, so
# only launches call this, after stop_robot.
refresh_serial_ports() {
    local rc=0
    docker exec "$CONTAINER_NAME" python3 /autonomous_ROS/tools/serial_ports_check.py || rc=$?
    if [[ $rc -eq 3 ]]; then
        log_info "Restarting the container, so its /dev has the serial ports as they are now..."
        docker restart "$CONTAINER_NAME" >/dev/null
        sleep 2
    fi
}

# Stops the stack, saving SLAM's map first when mapping, over the map the config names.
# "saved" skips that save, for nav and map2nav, which have just saved.
stop_robot() {
    log_info "Stopping all processes (Aggressive Cleanup)..."
    stop_camera_server

    if ! docker ps --format '{{.Names}}' | grep -q "^$CONTAINER_NAME$"; then
        log_warn "Container $CONTAINER_NAME is not running."
        return 0
    fi

    if [[ "${1:-}" != "saved" ]]; then
        local save_rc=0
        save_slam_map || save_rc=$?
        if [[ $save_rc -eq 1 ]]; then
            log_warn "Stopping anyway, so SLAM's unsaved map is lost."
        fi
    fi

    # pkill -f PATTERN kills this stop script too (the pattern is in bash -c),
    # so leftover nodes survive and the next launch double-binds the serial port.
    docker exec -i "$CONTAINER_NAME" python3 - <<'PY' || true
import os, signal
from pathlib import Path
needles = (
    "ros2 launch jetson_bot_bringup",
    "jetson_bot_diffdrive",
    "jetson_bot_imu",
    "jetson_bot_gui",
    "imu_filter_madgwick",
    "rplidar_composition",
    "rplidar_node",
    "lidar_motor_off",
    "async_slam_toolbox",
    "slam_toolbox",
    "rosbridge_websocket",
    "web_video_server",
    "robot_state_publisher",
    "static_transform_publisher",
    "ekf_node",
    "controller_manager",
    "nav2_",
    "gzserver",
    "gzclient",
    "gazebo",
    "rviz2",
    "socat",
)
me = os.getpid()
for proc in Path("/proc").iterdir():
    if not proc.name.isdigit():
        continue
    pid = int(proc.name)
    if pid == me:
        continue
    try:
        cmd = (proc / "cmdline").read_bytes().replace(b"\x00", b" ").decode("utf-8", "ignore")
    except Exception:
        continue
    if any(needle in cmd for needle in needles):
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
PY
    
    _cleanup_ports
    log_success "All processes terminated."
    sleep 2
}

# Print the running launch's map_name and map_dir, one per line: from the config.json it writes,
# or from the unified YAML if that file is missing.
read_map_settings() {
    docker exec -i "$CONTAINER_NAME" python3 - <<'PY'
import json
import yaml
try:
    with open('/autonomous_ROS/src/jetson_bot_gui/web/config.json') as f:
        web = json.load(f)
except (OSError, ValueError):
    web = {}
with open('/autonomous_ROS/src/jetson_bot_bringup/config/unified_robot_config.yaml') as f:
    params = yaml.safe_load(f)['global']['ros__parameters']
print(web.get('map_name') or params['map_name'])
print(web.get('map_dir') or params.get('map_dir', '/autonomous_ROS/maps'))
PY
}

# Save SLAM's map as <map_dir>/<name>, by default the map_name the launch uses, through the map
# saver mapping mode runs (tools/save_map.py), and check that it was written.
# Returns 0 when saved, 1 when the save failed, 2 when there was nothing to save because the
# container or slam_toolbox isn't running.
save_slam_map() {
    local name="${1:-}" settings map_name map_dir full_path
    if ! docker ps --format '{{.Names}}' | grep -q "^$CONTAINER_NAME$"; then
        return 2
    fi
    # The process, not `ros2 node list`, which can miss nodes while discovery is still running.
    if ! docker exec "$CONTAINER_NAME" pgrep -f 'lib/slam_toolbox/' >/dev/null 2>&1; then
        return 2
    fi
    if ! settings=$(read_map_settings); then
        log_error "Map not saved: map_name and map_dir couldn't be read from config.json or unified_robot_config.yaml."
        return 1
    fi
    map_name=$(sed -n 1p <<< "$settings")
    map_dir=$(sed -n 2p <<< "$settings")
    name="${name:-$map_name}"
    full_path="${map_dir}/${name%.yaml}"

    log_info "Saving SLAM's map as ${full_path} ..."
    if docker exec "$CONTAINER_NAME" bash -c 'source "$1" && python3 /autonomous_ROS/tools/save_map.py "$2"' \
            _ "$ROS_SETUP" "$full_path"; then
        log_success "Map saved: ${full_path}.yaml and .pgm"
        return 0
    fi
    log_error "Map NOT saved: ${full_path}"
    return 1
}

# nav and map2nav save SLAM's map first. If that save fails, they exit with the stack still
# mapping, so the map isn't lost.
save_before_nav() {
    local save_rc=0
    save_slam_map || save_rc=$?
    if [[ $save_rc -eq 1 ]]; then
        log_error "Still mapping, so SLAM's map isn't lost. Save it again with ./robot.sh save-map, or drop it with ./robot.sh stop f and then switch."
        exit 1
    fi
}

_cleanup_ports() {
    if ! docker ps --format '{{.Names}}' | grep -q "^$CONTAINER_NAME$"; then
        return 0
    fi

    docker exec "$CONTAINER_NAME" bash -c '
        for port in "$@"; do
            pids=$(netstat -tulpn 2>/dev/null | grep ":$port " | awk "{print \$7}" | cut -d/ -f1 | grep -E "^[0-9]+$" || true)
            for pid in $pids; do
                if [ -n "$pid" ]; then
                    kill -9 "$pid" 2>/dev/null || true
                fi
            done
        done
    ' _ 8000 9090 "$VNC_PORT" 8080 || true
}

enter_shell() {
    check_container
    if [ $# -gt 0 ]; then
        docker exec "$CONTAINER_NAME" bash -c "source ${ROS_SETUP} && source install/setup.bash 2>/dev/null || true && $*"
    else
        log_info "Entering container..."
        docker exec -it "$CONTAINER_NAME" bash -c "source ${ROS_SETUP} && source install/setup.bash 2>/dev/null || true && exec bash"
    fi
}

jetson_lan_ip() {
    local ip=""
    if [ -n "${SSH_CONNECTION:-}" ]; then
        ip=$(echo "$SSH_CONNECTION" | awk '{print $3}')
    fi
    if [ -z "$ip" ]; then
        ip=$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for (i=1;i<=NF;i++) if ($i=="src") {print $(i+1); exit}}')
    fi
    echo "$ip"
}

print_remote_access() {
    local lan_ip
    lan_ip=$(jetson_lan_ip)
    echo "--- Access from this PC (SSH client) ---"
    echo -e "Do ${YELLOW}not${NC} open http://localhost:8000 on your laptop. That is the Jetson, not your PC."
    if [ -n "$lan_ip" ]; then
        echo -e "Same Wi-Fi:  ${GREEN}http://${lan_ip}:8000${NC}"
        echo -e "Rosbridge:   ws://${lan_ip}:9090"
        echo -e "Camera:      http://${lan_ip}:8080"
        echo -e "VNC:         ${lan_ip}:${VNC_PORT}"
    fi
    echo "SSH tunnel (run on your PC, then browse http://localhost:8000):"
    if [ -n "$lan_ip" ]; then
        echo "  ssh -L 8000:127.0.0.1:8000 -L 9090:127.0.0.1:9090 -L 8080:127.0.0.1:8080 nvidia@${lan_ip}"
    else
        echo "  ssh -L 8000:127.0.0.1:8000 -L 9090:127.0.0.1:9090 -L 8080:127.0.0.1:8080 nvidia@<JETSON_IP>"
    fi
}

show_esp32_status() {
    echo "--- ESP32 ---"
    if ! docker ps --format '{{.Names}}' | grep -q "^$CONTAINER_NAME$"; then
        echo -e "ESP32:     ${RED}container down${NC}"
        return
    fi

    python3 - "$(dirname "$(readlink -f "$0")")/src/jetson_bot_diffdrive" <<'PY'
import os, sys
GREEN, YELLOW, RED, NC = "\033[0;32m", "\033[1;33m", "\033[0;31m", "\033[0m"
sys.path.insert(0, sys.argv[1])  # the motor board's port, by the rules launch and the bridge use
try:
    from jetson_bot_diffdrive.serial_ports import (
        com_socket_warning, esp32_socket, find_esp32_port, read_usb_id, serial_by_id)
except ImportError as exc:
    print(f"USB:       {YELLOW}WARN{NC}  can't check the ports: {exc}")
    raise SystemExit
print("USB list:")
by_id = serial_by_id()
for name, path in by_id.items():
    socket = esp32_socket(name, read_usb_id(os.path.basename(path))) if "ttyACM" in path else ""
    low = name.lower()
    tag = {"native": "ESP32", "com": "ESP32 COM"}.get(socket) or \
          ("lidar?" if "cp210" in low or "silicon" in low else "other")
    print(f"           {tag:9} {path}  ({name})")
if not by_id:
    print("           (no /dev/serial/by-id)")
esp, esp_id, socket = find_esp32_port()
if socket == "com":
    print(f"USB:       {YELLOW}WARN{NC}  {com_socket_warning(esp, esp_id)}")
elif esp:
    print(f"USB:       {GREEN}OK{NC}  {esp}" + (f"  ({esp_id})" if esp_id != esp else ""))
else:
    print(f"USB:       {RED}FAIL{NC}  ESP32 not on USB (check cable / power)")
PY

    docker exec -i "$CONTAINER_NAME" python3 - <<'PY' || true
import glob, os, sys
GREEN, YELLOW, RED, NC = "\033[0;32m", "\033[1;33m", "\033[0;31m", "\033[0m"
acm = [p for p in ("/dev/ttyACM0", "/dev/ttyACM1", "/dev/ttyACM2") if os.path.exists(p)]
holders = []
for fd in glob.glob("/proc/[0-9]*/fd/*"):
    try:
        target = os.readlink(fd)
    except OSError:
        continue
    if not target.startswith("/dev/ttyACM"):
        continue
    pid = fd.split("/")[2]
    try:
        cmd = open(f"/proc/{pid}/cmdline", "rb").read().replace(b"\x00", b" ").decode(errors="ignore")[:80]
    except OSError:
        cmd = ""
    item = f"{target} <- {cmd.strip() or pid}"
    if item not in holders:
        holders.append(item)
if holders:
    live = None
    try:  # the motor board's port, by the rules launch and the bridge use
        sys.path.insert(0, "/autonomous_ROS/src/jetson_bot_diffdrive")
        from jetson_bot_diffdrive.serial_ports import find_esp32_port
        live = find_esp32_port()[0]
    except ImportError:
        pass
    stale = live and all(live not in h and os.path.basename(live) not in h for h in holders)
    if stale:
        print(f"Lock:      {RED}STALE{NC}  bridge on old port, ESP32 is {live}")
        print("           " + holders[0])
    elif any("diffdrive" in h for h in holders):
        print(f"Lock:      {GREEN}OK{NC}  " + holders[0])
    else:
        print(f"Lock:      {YELLOW}WARN{NC}  " + holders[0])
    for extra in holders[1:]:
        print("           " + extra)
elif acm:
    print(f"Lock:      {YELLOW}WARN{NC}  {', '.join(acm)} present, not opened")
else:
    print(f"Lock:      {RED}FAIL{NC}  no ttyACM inside container (restart container after USB replug)")
PY

    docker exec -i "$CONTAINER_NAME" python3 - <<'PY' || echo -e "Bridge:     ${RED}FAIL${NC}  could not query ESP32"
import json, os, glob, time
GREEN, YELLOW, RED, NC = "\033[0;32m", "\033[1;33m", "\033[0;31m", "\033[0m"

bridge = False
for cmdline in glob.glob("/proc/[0-9]*/cmdline"):
    try:
        cmd = open(cmdline, "rb").read().replace(b"\x00", b" ").decode(errors="ignore")
    except OSError:
        continue
    if "diffdrive_node" in cmd:
        bridge = True
        break
print(("Bridge:     %sOK%s  diffdrive_bridge" % (GREEN, NC)) if bridge else
      ("Bridge:     %sFAIL%s  diffdrive_bridge not running" % (RED, NC)))

data = {}
try:
    # The bridge rewrites this every second. An older file is left over from a past run.
    if time.time() - os.path.getmtime("/tmp/esp32_status.json") < 5:
        with open("/tmp/esp32_status.json") as f:
            data = json.load(f)
except Exception:
    pass

if not data:
    print(f"Motors:     {YELLOW}WARN{NC}  waiting for /tmp/esp32_status.json (relaunch after build)")
    print(f"Encoders:   {YELLOW}WARN{NC}  need e <left> <right> lines from firmware")
    print(f"IMU serial: {YELLOW}WARN{NC}  need i ax ay az gx gy gz lines")
else:
    connected = data.get("connected")
    tx_age = float(data.get("tx_age_s", -1))
    enc_age = float(data.get("enc_age_s", -1))
    imu_age = float(data.get("imu_age_s", -1))
    rx_age = float(data.get("rx_age_s", -1))
    last_rx = data.get("last_rx") or "(none)"
    port = data.get("port", "?")
    tx_ok = data.get("tx_ok", 0)
    if connected and (tx_age < 0 or tx_age < 5):
        extra = f"tx {tx_ok} cmds" if tx_ok else "link open (drive in UI to count TX)"
        print(f"Motors:     {GREEN}OK{NC}  {port}  {extra}")
    elif connected:
        print(f"Motors:     {YELLOW}WARN{NC}  port open, last TX {tx_age}s ago")
    else:
        print(f"Motors:     {RED}FAIL{NC}  serial closed")
    enc = data.get("last_enc")
    imu = data.get("last_imu")
    enc_txt = f"L={enc[0]} R={enc[1]}" if isinstance(enc, list) and len(enc) >= 2 else ""
    if isinstance(imu, list) and len(imu) >= 6:
        imu_txt = f"acc={imu[0]},{imu[1]},{imu[2]}  gyro={imu[3]},{imu[4]},{imu[5]}"
    else:
        imu_txt = ""
    if 0 <= enc_age <= 1.5:
        print(f"Encoders:   {GREEN}OK{NC}  {enc_txt}  ({data.get('enc_ok', 0)} pkts)")
    elif 0 <= rx_age <= 1.5:
        print(f"Encoders:   {YELLOW}WARN{NC}  serial RX but not e-ticks  last: {last_rx}")
    else:
        print(f"Encoders:   {RED}FAIL{NC}  no e-lines (open-loop drive still possible)")
        print(f"            last RX: {last_rx}")
        print("            A silent board may be in its ROM download mode: "
              "./robot.sh stop f, then ./robot.sh esp32-reset")
    if 0 <= imu_age <= 1.5:
        print(f"IMU serial: {GREEN}OK{NC}  {imu_txt}  ({data.get('imu_ok', 0)} pkts)")
    else:
        print(f"IMU serial: {YELLOW}WARN{NC}  no i-lines yet  last RX: {last_rx}")
PY

    if docker exec "$CONTAINER_NAME" [ -f /tmp/sim.log ]; then
        local last
        last=$(docker exec "$CONTAINER_NAME" grep -E 'Connected to ESP32|Serial Error|Serial write error|Serial read error|ESP32 Reboot|Motor Bridge' /tmp/sim.log 2>/dev/null | tail -3)
        if echo "$last" | grep -qE 'write error|Serial Error|Input/output'; then
            echo -e "Log:       ${RED}I/O errors${NC} — USB dropped or stale ttyACM. Run: ./robot.sh robot"
            echo "$last" | sed 's/^/           /'
        elif echo "$last" | grep -q 'Connected to ESP32'; then
            echo -e "Log:       ${GREEN}OK${NC}"
            echo "$last" | tail -1 | sed 's/^/           /'
        elif [ -n "$last" ]; then
            echo -e "Log:       ${YELLOW}check${NC}"
            echo "$last" | sed 's/^/           /'
        fi
    fi
}

show_status() {
    log_info "Status:"
    docker ps -f "name=$CONTAINER_NAME" --format "table {{.Names}}\t{{.Status}}"

    local lan_ip
    lan_ip=$(jetson_lan_ip)
    
    if curl -s --connect-timeout 2 --max-time 3 http://localhost:8000 >/dev/null 2>&1; then
        echo -e "Web UI:    ${GREEN}OK${NC}  http://localhost:8000  (Jetson only)"
        [ -n "$lan_ip" ] && echo -e "           ${GREEN}http://${lan_ip}:8000${NC}  (open this on your PC)"
    else
        echo -e "Web UI:    ${RED}Offline${NC}"
    fi

    if docker exec "$CONTAINER_NAME" pgrep x11vnc >/dev/null 2>&1; then
        echo -e "VNC:       ${GREEN}OK${NC}  localhost:${VNC_PORT}"
        [ -n "$lan_ip" ] && echo -e "           ${lan_ip}:${VNC_PORT}"
    else
        echo -e "VNC:       ${RED}Offline${NC}"
    fi

    local serial_report serial_rc=0
    serial_report=$(docker exec "$CONTAINER_NAME" python3 /autonomous_ROS/tools/serial_ports_check.py 2>/dev/null) || serial_rc=$?
    if [[ $serial_rc -eq 0 ]]; then
        echo -e "Serial:    ${GREEN}OK${NC}  the container has the USB serial ports as they are"
    elif [[ $serial_rc -eq 3 ]]; then
        echo -e "Serial:    ${YELLOW}Stale${NC}  the next hardware launch restarts the container"
        echo "$serial_report" | sed 's/^Serial ports: /           /'
    fi

    echo "--- ROS Health ---"
    if ! docker exec "$CONTAINER_NAME" pgrep -f "main.launch.py" >/dev/null 2>&1; then
        echo -e "Launch:    ${RED}Crashed/Stop${NC}"
        return 0
    fi
    echo -e "Launch:    ${GREEN}Running${NC}"

    NODE_COUNT=$(docker exec "$CONTAINER_NAME" bash -c "source ${ROS_SETUP} && ros2 node list 2>/dev/null | wc -l" 2>/dev/null || echo "0")
    echo -e "Nodes:     ${GREEN}${NODE_COUNT}${NC}"

    USE_SIM=$(docker exec "$CONTAINER_NAME" python3 -c "import json,os; p='/autonomous_ROS/src/jetson_bot_gui/web/config.json'; print(json.load(open(p))['use_sim']) if os.path.exists(p) else print('unknown')" 2>/dev/null || echo "unknown")
    CURRENT_MODE=$(docker exec "$CONTAINER_NAME" python3 -c "import json,os; p='/autonomous_ROS/src/jetson_bot_gui/web/config.json'; print(json.load(open(p))['mode']) if os.path.exists(p) else print('unknown')" 2>/dev/null || echo "unknown")
    echo -e "Mode:      ${BLUE}${CURRENT_MODE}${NC} ($( [[ "$USE_SIM" == "False" ]] && echo "Hardware" || echo "Sim" ))"

    if [[ "$USE_SIM" == "False" ]]; then
        if docker exec "$CONTAINER_NAME" bash -c "source ${ROS_SETUP} && ros2 node list 2>/dev/null | grep -q diffdrive_bridge" 2>/dev/null; then
            echo -e "Control:   ${GREEN}OK (HW Bridge)${NC}"
        else
            echo -e "Control:   ${RED}Bridge Offline/Crashed${NC}"
        fi
    else
        if docker exec "$CONTAINER_NAME" bash -c "source ${ROS_SETUP} && ros2 node list 2>/dev/null | grep -q controller_manager" 2>/dev/null; then
            echo -e "Control:   ${GREEN}OK (Simulation)${NC}"
        else
            echo -e "Control:   ${YELLOW}Starting...${NC}"
        fi
    fi

    show_esp32_status

    echo "--- Hardware Audit (from logs) ---"
    if docker exec "$CONTAINER_NAME" [ -f /tmp/sim.log ]; then
        docker exec "$CONTAINER_NAME" awk '/🔍 HARDWARE AUDIT STARTING.../,/==================================================/' /tmp/sim.log | sed 's/🔍//g; s/❌//g; s/✅//g; s/🛑//g; s/🚀//g'
    else
        echo -e "${YELLOW}No audit data available yet.${NC}"
    fi
}

verify_fusion() {
    log_info "Running EKF/fusion + health verification inside Docker..."
    docker exec "$CONTAINER_NAME" bash -c "
        source ${ROS_SETUP} 2>/dev/null || true
        source /autonomous_ROS/install/setup.bash 2>/dev/null || true
        echo '=== Odom rates ==='
        timeout 5 ros2 topic hz /odom 2>/dev/null | head -3 || echo 'no /odom (start stack)'
        timeout 5 ros2 topic hz /odom_filtered 2>/dev/null | head -3 || echo 'no /odom_filtered (launch with EKF)'
        echo '=== TF / IMU link ==='
        ros2 topic echo /tf_static --once 2>/dev/null | grep -E 'imu_link|base_link' | head -3 || echo 'check rsp or launch'
        echo '=== Fusion nodes (if running) ==='
        ros2 node list 2>/dev/null | grep -E 'ekf|diffdrive|imu_filter' | head -5 || echo 'no fusion nodes active'
    "
}

# ── Main Dispatcher ───────────────────────────────────────────────────────────

case "${1:-help}" in
    up)              shift; stop_robot; _launch "$@" ;;
    sim)             shift; stop_robot; _launch "sim:=true viz:=true $@" ;;
    robot)           shift; stop_robot; _launch "sim:=false viz:=false $@" ;;
    nav)             shift; save_before_nav; stop_robot saved; _launch "mode:=navigation $@" ;;
    map2nav)         shift; save_before_nav; stop_robot saved; _launch "mode:=navigation $@" ;;
    save-map)
        shift
        save_rc=0
        save_slam_map "${1:-}" || save_rc=$?
        if [[ $save_rc -eq 2 ]]; then
            log_error "Nothing to save: slam_toolbox isn't running in ${CONTAINER_NAME}. Start mapping first."
        fi
        exit $save_rc
        ;;
    image)           build_image ;;
    build)           build_workspace ;;
    auto)            install_deps; build_workspace ;;
    status)          show_status ;;
    camera-color)    calibrate_camera_color ;;
    lidar-off)       check_container; stop_lidar_motor ;;
    esp32-reset)
        check_container
        if docker exec "$CONTAINER_NAME" pgrep -f main.launch.py >/dev/null 2>&1; then
            log_error "The stack is running, and its bridge has the motor board's port. Stop it first: ./robot.sh stop f"
            exit 1
        fi
        board_rc=0
        check_motor_board || board_rc=$?
        if [[ $MOTOR_BOARD_RESTARTED -eq 1 ]]; then
            stop_lidar_motor  # the restart ended the lidar's holder
        fi
        exit $board_rc
        ;;
    remote)          print_remote_access ;;
    logs)            docker exec "$CONTAINER_NAME" tail -f /tmp/sim.log ;;
    verify)          verify_fusion ;;
    watch)
        log_info "Watching status (Ctrl+C to stop)..."
        while true; do
            clear
            show_status
            sleep 10
        done
        ;;
    clean)           docker exec "$CONTAINER_NAME" bash -c "cd /autonomous_ROS && rm -rf build install log" ;;
    shell)           shift; enter_shell "$@" ;;
    stop)
        shift
        if [[ "$1" == "f" ]]; then
            log_info "Force restarting container..."
            docker restart "$CONTAINER_NAME"
            sleep 2
        fi
        stop_robot
        stop_lidar_motor
        ;;
    *)               show_help ;;
esac
