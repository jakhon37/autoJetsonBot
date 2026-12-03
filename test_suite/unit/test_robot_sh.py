"""
robot.sh Tests
Checks the command dispatcher with stub commands, so no Docker or ROS is needed
"""
import os
import platform
import re
import shutil
import subprocess
import tempfile
import unittest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
ROBOT_SH = os.path.join(REPO_ROOT, "robot.sh")

# robot.sh's stop and launch paths act on the Jetson host's camera server, so the tests that run
# them skip on a Jetson. /etc/nv_tegra_release is on the host only, but a container shares the
# host's kernel, and L4T's kernel release ends in "-tegra", so this holds in the robot's container.
ON_JETSON = os.path.exists("/etc/nv_tegra_release") or "tegra" in platform.release()

# Stand-ins for the commands `./robot.sh watch` runs. docker only answers `ps`, so
# show_status finds no launch and returns early. sleep fails on its second call,
# which ends the loop through `set -e`.
STUBS = {
    "docker": '[ "$1" = "ps" ]\n',
    "curl": "exit 7\n",
    "clear": "exit 0\n",
    "sleep": 'echo "$@" >> "$SLEEP_LOG"\ncount=$(wc -l < "$SLEEP_LOG")\n[ $count -lt 2 ]\n',
}


def _dispatcher_labels():
    """Return the command labels of robot.sh's main case statement, in order"""
    with open(ROBOT_SH) as f:
        text = f.read()
    block = text.split('case "${1:-help}" in', 1)[1].split("\nesac", 1)[0]
    return re.findall(r"^ {4}([\w|*-]+)\)", block, re.MULTILINE)


class TestRobotShDispatcher(unittest.TestCase):
    """Test the ./robot.sh command dispatcher"""

    def test_commands_are_defined_once(self):
        """Test that no command has two case arms, since bash only runs the first"""
        labels = _dispatcher_labels()
        self.assertIn("watch", labels)
        duplicates = sorted({label for label in labels if labels.count(label) > 1})
        self.assertEqual(duplicates, [], f"Commands defined more than once: {duplicates}")

    def test_watch_refreshes_status(self):
        """Test that watch reruns show_status every 10 s"""
        stub_dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, stub_dir)
        for name, body in STUBS.items():
            path = os.path.join(stub_dir, name)
            with open(path, "w") as f:
                f.write("#!/bin/sh\n" + body)
            os.chmod(path, 0o755)
        sleep_log = os.path.join(stub_dir, "sleep.log")
        run_env = dict(os.environ, PATH=stub_dir + os.pathsep + os.environ.get("PATH", ""),
                       SLEEP_LOG=sleep_log)

        result = subprocess.run(["bash", ROBOT_SH, "watch"], cwd=REPO_ROOT, env=run_env,
                                capture_output=True, text=True, timeout=30)

        self.assertIn("Watching status", result.stdout)
        self.assertEqual(result.stdout.count("--- ROS Health ---"), 2,
                         f"Expected two status refreshes, got:\n{result.stdout}")
        with open(sleep_log) as f:
            self.assertEqual(f.read().split(), ["10", "10"])

    def test_lidar_motor_is_stopped_after_stop_and_freed_for_a_launch(self):
        """Test that stop holds the lidar's motor off, and that every launch frees its port"""
        # The holder keeps the lidar's port open. If a launch left it running, the lidar driver
        # would share the port with it.
        with open(ROBOT_SH) as f:
            text = f.read()
        stop_robot = text.split("stop_robot() {", 1)[1].split("\n}\n", 1)[0]
        self.assertIn('"lidar_motor_off"', stop_robot)
        dispatcher = text.split('case "${1:-help}" in', 1)[1].split("\nesac", 1)[0]
        stop_arm = dispatcher.split("\n    stop)", 1)[1].split(";;", 1)[0]
        self.assertIn("stop_lidar_motor", stop_arm)
        for launch in ("up", "sim", "robot", "nav", "map2nav"):
            arm = dispatcher.split(f"\n    {launch})", 1)[1].split(";;", 1)[0]
            self.assertIn("stop_robot", arm, launch)
            self.assertNotIn("stop_lidar_motor", arm, launch)


# A docker that says the container runs, answers the slam_toolbox process check with
# $SLAM_RUNNING, gives the launch's map settings, and makes tools/save_map.py succeed when
# $SAVE_OK is 1. It logs every call, and each path save_map.py is given.
DOCKER_STUB = r"""
echo "$*" >> "$DOCKER_LOG"
case "$1" in
    ps) echo auto_ros_humble; exit 0 ;;
    exec) ;;
    *) exit 0 ;;
esac
case "$*" in
    *"pgrep -f lib/slam_toolbox/"*) [ "$SLAM_RUNNING" = 1 ]; exit ;;
    *save_map.py*)
        for last; do :; done
        echo "$last" >> "$SAVE_LOG"
        [ "$SAVE_OK" = 1 ]; exit ;;
    *" python3 -"*)
        script=$(cat)
        case "$script" in
            *unified_robot_config.yaml*) printf 'lab_map_v3\n/autonomous_ROS/maps\n' ;;
        esac ;;
esac
exit 0
"""


@unittest.skipIf(ON_JETSON, "stop would end a camera server running on this Jetson")
class TestRobotShMapSaving(unittest.TestCase):
    """Test that robot.sh saves SLAM's map through tools/save_map.py and acts on the result"""

    def run_robot_sh(self, *args, slam_running=True, save_ok=True):
        stub_dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, stub_dir)
        for name, body in (("docker", DOCKER_STUB), ("sleep", "exit 0\n")):
            path = os.path.join(stub_dir, name)
            with open(path, "w") as f:
                f.write("#!/bin/sh\n" + body)
            os.chmod(path, 0o755)
        self.docker_log = os.path.join(stub_dir, "docker.log")
        self.save_log = os.path.join(stub_dir, "save.log")
        open(self.save_log, "w").close()
        run_env = dict(os.environ, PATH=stub_dir + os.pathsep + os.environ.get("PATH", ""),
                       DOCKER_LOG=self.docker_log, SAVE_LOG=self.save_log,
                       SLAM_RUNNING="1" if slam_running else "0",
                       SAVE_OK="1" if save_ok else "0", CONTAINER_NAME="auto_ros_humble")
        return subprocess.run(["bash", ROBOT_SH, *args], cwd=REPO_ROOT, env=run_env,
                              capture_output=True, text=True, timeout=30)

    def saves(self):
        with open(self.save_log) as f:
            return f.read().split()

    def docker_calls(self):
        with open(self.docker_log) as f:
            return f.read()

    def test_save_map_uses_the_launch_map_name(self):
        """Test that save-map saves as the map the launch uses, or as the name given"""
        result = self.run_robot_sh("save-map")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("Map saved", result.stdout)
        self.assertEqual(self.saves(), ["/autonomous_ROS/maps/lab_map_v3"])

        self.run_robot_sh("save-map", "lab_map_v4.yaml")
        self.assertEqual(self.saves(), ["/autonomous_ROS/maps/lab_map_v4"])

    def test_failed_save_is_reported(self):
        """Test that save-map exits 1 and says so when the save fails"""
        result = self.run_robot_sh("save-map", save_ok=False)
        self.assertEqual(result.returncode, 1)
        self.assertIn("Map NOT saved", result.stdout)
        self.assertNotIn("Map saved", result.stdout)

    def test_nothing_to_save_without_slam(self):
        """Test that save-map exits 2 when slam_toolbox isn't running, and saves nothing"""
        result = self.run_robot_sh("save-map", slam_running=False)
        self.assertEqual(result.returncode, 2)
        self.assertIn("Nothing to save", result.stdout + result.stderr)
        self.assertEqual(self.saves(), [])

    def test_nav_keeps_mapping_when_the_save_fails(self):
        """Test that nav and map2nav stop nothing and launch nothing after a failed save"""
        for command in ("nav", "map2nav"):
            result = self.run_robot_sh(command, "sim:=true", save_ok=False)
            self.assertEqual(result.returncode, 1, command)
            self.assertIn("Still mapping", result.stdout + result.stderr)
            self.assertNotIn("ros2 launch", self.docker_calls())
            self.assertNotIn("Stopping all processes", result.stdout)

    def test_nav_saves_once_then_switches(self):
        """Test that nav saves the map once, not again while stopping, then launches Nav2"""
        result = self.run_robot_sh("nav", "sim:=true")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(self.saves(), ["/autonomous_ROS/maps/lab_map_v3"])
        self.assertIn("Stopping all processes", result.stdout)
        self.assertRegex(self.docker_calls(), r"ros2 launch jetson_bot_bringup main\.launch\.py "
                                              r"mode:=navigation sim:=true")

    def test_stop_stops_even_when_the_save_fails(self):
        """Test that stop saves first, and still stops when the save fails"""
        result = self.run_robot_sh("stop", save_ok=False)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(self.saves(), ["/autonomous_ROS/maps/lab_map_v3"])
        self.assertIn("Map NOT saved", result.stdout)
        self.assertIn("All processes terminated", result.stdout)


# A docker that says the container runs. Each call of tools/esp32_check.py exits with the next of
# $CHECK_CODES. pgrep finds the stack only when $STACK_RUNNING is 1, and never slam_toolbox or the
# lidar's holder. The unified YAML's use_sim reads true when $YAML_SIM is 1. Every call is logged.
BOARD_DOCKER_STUB = r"""
echo "$*" >> "$DOCKER_LOG"
case "$1" in
    ps) echo auto_ros_humble; exit 0 ;;
    exec) ;;
    *) exit 0 ;;
esac
case "$*" in
    *esp32_check.py*)
        n=$(grep -c esp32_check.py "$DOCKER_LOG")
        code=$(echo "$CHECK_CODES" | cut -d' ' -f"$n")
        echo "Motor board: check $n"
        exit "${code:-0}" ;;
    *"pgrep -f main.launch.py"*) [ "$STACK_RUNNING" = 1 ]; exit ;;
    *"pgrep -f lidar_motor_off.py"*|*"pgrep -f lib/slam_toolbox/"*) exit 1 ;;
    *" python3 -"*)
        script=$(cat)
        case "$script" in
            *use_sim*) [ "$YAML_SIM" = 1 ]; exit ;;
        esac ;;
esac
exit 0
"""


@unittest.skipIf(ON_JETSON, "a launch would start the camera server on this Jetson")
class TestRobotShMotorBoardCheck(unittest.TestCase):
    """Test that hardware launches check the motor board first, and act on what it finds"""

    def run_robot_sh(self, *args, codes="0", yaml_sim=False, stack_running=False, **env):
        stub_dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, stub_dir)
        for name, body in (("docker", BOARD_DOCKER_STUB), ("sleep", "exit 0\n")):
            path = os.path.join(stub_dir, name)
            with open(path, "w") as f:
                f.write("#!/bin/sh\n" + body)
            os.chmod(path, 0o755)
        self.docker_log = os.path.join(stub_dir, "docker.log")
        open(self.docker_log, "w").close()
        run_env = {name: value for name, value in os.environ.items() if name != "ESP32_CHECK"}
        run_env.update(PATH=stub_dir + os.pathsep + os.environ.get("PATH", ""),
                       DOCKER_LOG=self.docker_log, CHECK_CODES=codes,
                       YAML_SIM="1" if yaml_sim else "0",
                       STACK_RUNNING="1" if stack_running else "0",
                       CONTAINER_NAME="auto_ros_humble", **env)
        return subprocess.run(["bash", ROBOT_SH, *args], cwd=REPO_ROOT, env=run_env,
                              capture_output=True, text=True, timeout=30)

    def calls(self):
        with open(self.docker_log) as f:
            return f.read().splitlines()

    def checks(self):
        return [call for call in self.calls() if "esp32_check.py" in call]

    def launched(self):
        return any("ros2 launch" in call for call in self.calls())

    def lidar_held(self):
        return any("lidar_motor_off.py >" in call for call in self.calls())

    def test_a_talking_board_is_launched(self):
        """Test that robot checks the board, with recovery, before it launches"""
        result = self.run_robot_sh("robot")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(self.checks(),
                         ["exec auto_ros_humble python3 /autonomous_ROS/tools/esp32_check.py "
                          "--recover"])
        calls = self.calls()
        launch = next(i for i, call in enumerate(calls) if "ros2 launch" in call)
        self.assertLess(calls.index(self.checks()[0]), launch)
        stop = next(i for i, call in enumerate(calls) if "pgrep -f lib/slam_toolbox/" in call)
        self.assertLess(stop, calls.index(self.checks()[0]), "the bridge must be stopped first")

    def test_a_silent_board_is_not_launched(self):
        """Test that a failed check stops the launch, and holds the lidar's motor stopped"""
        for code in ("1", "2", "4"):
            result = self.run_robot_sh("robot", codes=code)
            self.assertEqual(result.returncode, 1, code)
            self.assertIn("Not launching", result.stdout + result.stderr)
            self.assertFalse(self.launched(), code)
            self.assertTrue(self.lidar_held(), code)

    def test_a_moved_board_restarts_the_container_once(self):
        """Test that a board on a port the container lacks restarts it, once, and checks again"""
        result = self.run_robot_sh("robot", codes="3 0")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(self.calls().count("restart auto_ros_humble"), 1)
        self.assertEqual(len(self.checks()), 2)
        self.assertTrue(self.launched())

        result = self.run_robot_sh("robot", codes="3 3")
        self.assertEqual(result.returncode, 1)
        self.assertEqual(self.calls().count("restart auto_ros_humble"), 1)
        self.assertEqual(len(self.checks()), 2)
        self.assertFalse(self.launched())

    def test_only_hardware_launches_are_checked(self):
        """Test that the check follows main.launch.py's rule for simulation: the last sim:=, or
        else the unified YAML's use_sim"""
        for args, yaml_sim, checked in ((("sim",), False, False),
                                        (("robot",), True, True),
                                        (("robot", "sim:=true"), False, False),
                                        (("nav", "sim:=TRUE"), False, False),
                                        (("map2nav",), False, True),
                                        (("up",), False, True),
                                        (("up",), True, False)):
            result = self.run_robot_sh(*args, yaml_sim=yaml_sim)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertEqual(len(self.checks()), 1 if checked else 0, (args, yaml_sim))
            self.assertTrue(self.launched(), args)

    def test_the_check_can_be_skipped(self):
        """Test that ESP32_CHECK=0 launches without the check, and says so"""
        result = self.run_robot_sh("robot", codes="1", ESP32_CHECK="0")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(self.checks(), [])
        self.assertIn("ESP32_CHECK=0", result.stdout + result.stderr)
        self.assertTrue(self.launched())

    def test_esp32_reset_runs_the_check_alone(self):
        """Test that esp32-reset runs the check, launches nothing, and refuses while the stack
        runs"""
        for codes, status in (("0", 0), ("1", 1), ("2", 2)):
            result = self.run_robot_sh("esp32-reset", codes=codes)
            self.assertEqual(result.returncode, status, result.stdout + result.stderr)
            self.assertEqual(len(self.checks()), 1)
            self.assertFalse(self.launched())
            self.assertFalse(self.lidar_held(), "nothing ended the lidar's holder")

        result = self.run_robot_sh("esp32-reset", codes="3 0")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(self.calls().count("restart auto_ros_humble"), 1)
        self.assertTrue(self.lidar_held(), "the restart ended the lidar's holder")

        result = self.run_robot_sh("esp32-reset", stack_running=True)
        self.assertEqual(result.returncode, 1)
        self.assertIn("The stack is running", result.stdout + result.stderr)
        self.assertEqual(self.checks(), [])


# A docker that says the container runs and the virtual display is up, but not x11vnc. ss
# reports a listener on port $PORT_TAKEN, as vino-server's on 5900 on the Jetson. Every call is
# logged.
VNC_DOCKER_STUB = r"""
echo "$*" >> "$DOCKER_LOG"
case "$1" in
    ps) echo auto_ros_humble; exit 0 ;;
    exec) ;;
    *) exit 0 ;;
esac
case "$*" in
    *"pgrep x11vnc"*|*"pgrep -f lib/slam_toolbox/"*) exit 1 ;;
    *" ss -Hltn sport = :$PORT_TAKEN") echo "LISTEN 0 5 0.0.0.0:$PORT_TAKEN 0.0.0.0:*" ;;
esac
exit 0
"""


@unittest.skipIf(ON_JETSON, "stop would end a camera server running on this Jetson")
class TestRobotShVnc(unittest.TestCase):
    """Test that the VNC view avoids port 5900, which vino-server holds on the Jetson"""

    def run_sim(self, port_taken, **env):
        stub_dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, stub_dir)
        for name, body in (("docker", VNC_DOCKER_STUB), ("sleep", "exit 0\n")):
            path = os.path.join(stub_dir, name)
            with open(path, "w") as f:
                f.write("#!/bin/sh\n" + body)
            os.chmod(path, 0o755)
        self.docker_log = os.path.join(stub_dir, "docker.log")
        open(self.docker_log, "w").close()
        run_env = {name: value for name, value in os.environ.items() if name != "VNC_PORT"}
        run_env.update(PATH=stub_dir + os.pathsep + os.environ.get("PATH", ""),
                       DOCKER_LOG=self.docker_log, PORT_TAKEN=str(port_taken),
                       CONTAINER_NAME="auto_ros_humble",
                       SSH_CONNECTION="192.0.2.1 50000 192.0.2.7 22", **env)
        result = subprocess.run(["bash", ROBOT_SH, "sim"], cwd=REPO_ROOT, env=run_env,
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        return result.stdout + result.stderr

    def x11vnc_ports(self):
        with open(self.docker_log) as f:
            return re.findall(r"x11vnc .*-rfbport (\d+)", f.read())

    def test_vnc_uses_5901_beside_vino(self):
        """Test that x11vnc listens on 5901 while 5900 is taken, and that remote access says so"""
        output = self.run_sim(5900)
        self.assertEqual(self.x11vnc_ports(), ["5901"])
        self.assertIn("VNC:         192.0.2.7:5901", output)

    def test_vnc_port_can_be_chosen(self):
        """Test that VNC_PORT moves the VNC view"""
        output = self.run_sim(5900, VNC_PORT="5907")
        self.assertEqual(self.x11vnc_ports(), ["5907"])
        self.assertIn("192.0.2.7:5907", output)

    def test_a_taken_port_is_reported(self):
        """Test that a taken VNC port is named, and x11vnc isn't started to fail on it"""
        output = self.run_sim(5901)
        self.assertEqual(self.x11vnc_ports(), [])
        self.assertIn("port 5901 is taken", output)
        with open(self.docker_log) as f:
            self.assertIn("ros2 launch", f.read(), "the launch goes on")


# A docker that says the container runs and the motor board talks. Each call of
# tools/serial_ports_check.py exits with the next of $SERIAL_CODES, saying what's stale on a 3.
# The unified YAML's use_sim reads true when $YAML_SIM is 1. Every call is logged.
SERIAL_DOCKER_STUB = r"""
echo "$*" >> "$DOCKER_LOG"
case "$1" in
    ps) echo auto_ros_humble; exit 0 ;;
    exec) ;;
    *) exit 0 ;;
esac
case "$*" in
    *serial_ports_check.py*)
        n=$(grep -c serial_ports_check.py "$DOCKER_LOG")
        code=$(echo "$SERIAL_CODES" | cut -d' ' -f"$n")
        if [ "${code:-0}" = 3 ]; then
            echo "Serial ports: ttyUSB1 (10c4:ea60 CP2102) is on USB, but this container has no /dev/ttyUSB1."
        fi
        exit "${code:-0}" ;;
    *"pgrep -f main.launch.py"*|*"pgrep -f lidar_motor_off.py"*|*"pgrep -f lib/slam_toolbox/"*)
        exit 1 ;;
    *" python3 -"*)
        script=$(cat)
        case "$script" in
            *use_sim*) [ "$YAML_SIM" = 1 ]; exit ;;
        esac ;;
esac
exit 0
"""


@unittest.skipIf(ON_JETSON, "a launch would start the camera server on this Jetson")
class TestRobotShSerialPorts(unittest.TestCase):
    """Test that hardware launches restart a container whose /dev has gone stale"""

    def run_robot_sh(self, *args, codes="0", yaml_sim=False):
        stub_dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, stub_dir)
        for name, body in (("docker", SERIAL_DOCKER_STUB), ("sleep", "exit 0\n"),
                           ("curl", "exit 7\n")):
            path = os.path.join(stub_dir, name)
            with open(path, "w") as f:
                f.write("#!/bin/sh\n" + body)
            os.chmod(path, 0o755)
        self.docker_log = os.path.join(stub_dir, "docker.log")
        open(self.docker_log, "w").close()
        run_env = {name: value for name, value in os.environ.items() if name != "ESP32_CHECK"}
        run_env.update(PATH=stub_dir + os.pathsep + os.environ.get("PATH", ""),
                       DOCKER_LOG=self.docker_log, SERIAL_CODES=codes,
                       YAML_SIM="1" if yaml_sim else "0", CONTAINER_NAME="auto_ros_humble",
                       SSH_CONNECTION="192.0.2.1 50000 192.0.2.7 22")
        return subprocess.run(["bash", ROBOT_SH, *args], cwd=REPO_ROOT, env=run_env,
                              capture_output=True, text=True, timeout=30)

    def calls(self):
        with open(self.docker_log) as f:
            return f.read().splitlines()

    def index(self, text):
        return next(i for i, call in enumerate(self.calls()) if text in call)

    def port_checks(self):
        return [call for call in self.calls() if "serial_ports_check.py" in call]

    def test_a_hardware_launch_checks_the_ports_first(self):
        """Test that robot checks the container's ports before the motor board, and goes on"""
        result = self.run_robot_sh("robot")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(self.port_checks(),
                         ["exec auto_ros_humble python3 "
                          "/autonomous_ROS/tools/serial_ports_check.py"])
        self.assertLess(self.index("serial_ports_check.py"), self.index("esp32_check.py"))
        self.assertLess(self.index("pgrep -f lib/slam_toolbox/"), self.index("serial_ports_check"),
                        "the stack must be stopped first")
        self.assertNotIn("restart auto_ros_humble", self.calls())
        self.assertLess(self.index("esp32_check.py"), self.index("ros2 launch"))

    def test_a_stale_dev_restarts_the_container_before_the_board_check(self):
        """Test that a stale /dev, as after the drop-out of 2026-12-03, restarts the container"""
        result = self.run_robot_sh("nav", codes="3")
        output = result.stdout + result.stderr
        self.assertEqual(result.returncode, 0, output)
        self.assertEqual(self.calls().count("restart auto_ros_humble"), 1)
        self.assertLess(self.index("serial_ports_check.py"), self.index("restart auto_ros_humble"))
        self.assertLess(self.index("restart auto_ros_humble"), self.index("esp32_check.py"))
        self.assertIn("has no /dev/ttyUSB1", output)
        self.assertIn("Restarting the container, so its /dev has the serial ports", output)
        self.assertTrue(any("ros2 launch" in call for call in self.calls()))

    def test_a_check_that_fails_restarts_nothing(self):
        """Test that a check that can't run leaves the container alone, and the launch goes on"""
        result = self.run_robot_sh("robot", codes="1")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertNotIn("restart auto_ros_humble", self.calls())
        self.assertTrue(any("ros2 launch" in call for call in self.calls()))

    def test_only_hardware_launches_check_the_ports(self):
        """Test that simulation and stop leave the ports unchecked, so they never restart"""
        for args, yaml_sim in ((("sim",), False), (("up",), True), (("stop",), False),
                               (("lidar-off",), False)):
            result = self.run_robot_sh(*args, codes="3", yaml_sim=yaml_sim)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertEqual(self.port_checks(), [], args)
            self.assertNotIn("restart auto_ros_humble", self.calls(), args)

    def test_status_shows_stale_ports(self):
        """Test that status says whether the container's /dev is stale, and what's wrong"""
        result = self.run_robot_sh("status", codes="3")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("Stale", result.stdout)
        self.assertIn("           ttyUSB1 (10c4:ea60 CP2102) is on USB", result.stdout)
        self.assertNotIn("restart auto_ros_humble", self.calls())

        result = self.run_robot_sh("status", codes="0")
        self.assertRegex(result.stdout, r"Serial: .*OK")


if __name__ == "__main__":
    unittest.main(verbosity=2)
