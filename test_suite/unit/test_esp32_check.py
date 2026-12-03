"""
Motor Board Check Tests
Checks tools/esp32_check.py against a made-up /dev, sysfs and /proc, a board that sends what each
test says, and a stand-in for esptool and pip, so no board or esptool is needed
"""
import contextlib
import importlib.util
import io
import os
import shutil
import subprocess
import sys
import tempfile
import types
import unittest
from unittest import mock

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
_spec = importlib.util.spec_from_file_location(
    "esp32_check", os.path.join(REPO_ROOT, "tools", "esp32_check.py"))
esp32_check = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(esp32_check)

# (USB vendor, product ID, product name) of the board's two sockets
NATIVE = ("303a", "1001", "USB JTAG/serial debug unit")
COM = ("1a86", "55d3", "USB Single Serial")

# What the firmware sends every 20 ms, an e line and, while the IMU answers, an i line
E_LINE = b"e 120 -118 4000000\r\n"
I_LINE = b"i 0.20 0.14 -9.94 -0.0100 0.0100 0.0100\r\n"


class FakePort:
    """An open serial port that hands out what the board sends, and fails the test on a write"""

    def __init__(self, next_chunk):
        self.next_chunk = next_chunk

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def read(self, size):
        return self.next_chunk()

    def write(self, data):
        raise AssertionError("the check must send nothing")


class FakeRobot:
    """The container's view of the robot: /dev, sysfs, /proc, the motor board, esptool and pip.

    board is what the board runs: "firmware", "download" (ROM download mode), "hung" (silent, and
    no ROM loader answers) or "stale" (one old line left in its USB buffer, then silence).
    """

    def __init__(self, test, board="firmware", imu=True, esptool_installed=True):
        self.root = tempfile.mkdtemp()
        test.addCleanup(shutil.rmtree, self.root)
        self.dev = os.path.join(self.root, "dev")
        self.sys_class_tty = os.path.join(self.root, "sys", "class", "tty")
        self.proc = os.path.join(self.root, "proc")
        self.esptool_dir = os.path.join(self.root, "esptool")
        self.log = os.path.join(self.root, "esp32_check.log")
        for path in (self.dev, self.sys_class_tty, self.proc):
            os.makedirs(path)
        if esptool_installed:
            self.install_esptool()
        self.board = board
        self.imu = imu
        self.after_reset = "firmware"  # what the board runs after the watchdog reset
        self.comes_back_as = None  # (tty, whether the container has its node), if it moves
        self.pip_ok = True
        self.commands = []
        self.opened = []
        self.time = 0.0
        self.usb_number = 0

    def install_esptool(self):
        package = os.path.join(self.esptool_dir, "lib", "esptool")
        os.makedirs(package)
        open(os.path.join(package, "__init__.py"), "w").close()

    def plug(self, tty="ttyACM0", ids=NATIVE, node=True):
        """Show a USB serial device in sysfs, and its node in /dev if the container has it"""
        self.usb_number += 1
        usb = os.path.join(self.root, "sys", "devices", "usb1", f"1-2.{self.usb_number}")
        interface = os.path.join(usb, f"1-2.{self.usb_number}:1.0")  # cdc_acm's tty lives here
        os.makedirs(interface)
        for attr, value in zip(("idVendor", "idProduct", "product"), ids):
            with open(os.path.join(usb, attr), "w") as f:
                f.write(value + "\n")
        os.makedirs(os.path.join(self.sys_class_tty, tty))
        os.symlink(interface, os.path.join(self.sys_class_tty, tty, "device"))
        if node:
            open(os.path.join(self.dev, tty), "w").close()

    def unplug(self, tty):
        """Take a device off USB: sysfs loses it, the container's /dev keeps its node"""
        shutil.rmtree(os.path.join(self.sys_class_tty, tty))

    def hold(self, port, cmdline, pid=4242):
        """Make up a process that has the port open"""
        fd_dir = os.path.join(self.proc, str(pid), "fd")
        os.makedirs(fd_dir)
        os.symlink(port, os.path.join(fd_dir, "3"))
        with open(os.path.join(self.proc, str(pid), "cmdline"), "wb") as f:
            f.write(cmdline.replace(" ", "\0").encode() + b"\0")

    def open_serial(self, port):
        self.opened.append(os.path.basename(port))
        if not os.path.isdir(os.path.join(self.sys_class_tty, os.path.basename(port))):
            raise OSError(6, "could not open port: No such device or address")
        if self.board == "firmware":
            lines = E_LINE + (I_LINE if self.imu else b"")
            return FakePort(lambda: lines)
        if self.board == "stale":
            chunks = [E_LINE]
            return FakePort(lambda: chunks.pop() if chunks else b"")
        return FakePort(lambda: b"")

    def run(self, cmd, **kwargs):
        self.commands.append((cmd, kwargs))
        if cmd[0] == "pip3" or cmd[1:3] == ["-m", "pip"]:
            if self.pip_ok and "esptool==4.9.0" in cmd:
                self.install_esptool()
            return subprocess.CompletedProcess(cmd, 0 if self.pip_ok else 1, "", "")
        if cmd[1:3] != ["-m", "esptool"]:
            raise AssertionError(f"unexpected command {cmd}")
        if self.board != "download":
            return subprocess.CompletedProcess(
                cmd, 2, "Connecting......\nA fatal error occurred: Failed to connect to ESP32-S3:"
                " No serial data received.\n", "")
        if cmd[cmd.index("--after") + 1] == "watchdog_reset":
            self.board = self.after_reset
            if self.comes_back_as:
                tty, node = self.comes_back_as
                self.unplug("ttyACM0")
                self.plug(tty, node=node)
        return subprocess.CompletedProcess(cmd, 0, "Chip is ESP32-S3 (QFN56)\nMAC: made-up\n", "")

    def sleep(self, seconds):
        self.time += seconds

    def clock(self):
        return self.time

    def esptool_runs(self):
        return [cmd for cmd, _ in self.commands if cmd[1:3] == ["-m", "esptool"]]

    def check(self, recover=True):
        """Run the check, and return its exit status and what it printed"""
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            status = esp32_check.check(
                recover=recover, listen_s=0.01, dev=self.dev, sys_class_tty=self.sys_class_tty,
                proc=self.proc, open_serial=self.open_serial, run=self.run, sleep=self.sleep,
                clock=self.clock, esptool_dir=self.esptool_dir, log=self.log)
        return status, out.getvalue()


class TestEsp32Check(unittest.TestCase):
    """Test that the check listens first, and resets only a board in download mode"""

    def test_a_talking_board_passes_without_esptool(self):
        """Test that a board sending e and i lines passes, and esptool never runs"""
        robot = FakeRobot(self)
        robot.plug()
        status, out = robot.check()
        self.assertEqual(status, esp32_check.TALKING, out)
        self.assertIn("talking on", out)
        self.assertEqual(robot.commands, [])
        self.assertEqual(robot.opened, ["ttyACM0"])

    def test_no_imu_lines_pass_with_a_warning(self):
        """Test that e lines without i lines pass, with a warning that the IMU isn't answering"""
        robot = FakeRobot(self, imu=False)
        robot.plug()
        status, out = robot.check()
        self.assertEqual(status, esp32_check.TALKING, out)
        self.assertIn("IMU isn't answering", out)

    def test_a_stale_line_is_still_silence(self):
        """Test that one old line in the board's USB buffer doesn't pass for a running firmware"""
        robot = FakeRobot(self, board="stale")
        robot.plug()
        status, out = robot.check(recover=False)
        self.assertEqual(status, esp32_check.SILENT, out)
        self.assertIn("1 e lines", out)

    def test_silence_without_recover_runs_no_esptool(self):
        """Test that without --recover a silent board is only reported"""
        robot = FakeRobot(self, board="download")
        robot.plug()
        status, out = robot.check(recover=False)
        self.assertEqual(status, esp32_check.SILENT, out)
        self.assertIn("./robot.sh esp32-reset", out)
        self.assertEqual(robot.commands, [])

    def test_download_mode_is_confirmed_then_woken(self):
        """Test that a silent board is asked without a reset, then woken by the watchdog"""
        robot = FakeRobot(self, board="download")
        robot.plug()
        status, out = robot.check()
        self.assertEqual(status, esp32_check.TALKING, out)
        self.assertIn("download mode", out)
        self.assertIn("awake after the watchdog reset", out)
        port = os.path.join(robot.dev, "ttyACM0")
        expected = [[sys.executable, "-m", "esptool", "--chip", "esp32s3", "--port", port,
                     "--before", "no_reset", "--after", after, "--no-stub", "read_mac"]
                    for after in ("no_reset", "watchdog_reset")]
        self.assertEqual(robot.esptool_runs(), expected)
        for _, kwargs in robot.commands:
            self.assertEqual(kwargs["cwd"], "/tmp")
            self.assertEqual(kwargs["env"]["PYTHONPATH"], os.path.join(robot.esptool_dir, "lib"))
        with open(robot.log) as f:
            self.assertIn("--after watchdog_reset", f.read())

    def test_no_reset_when_the_rom_loader_doesnt_answer(self):
        """Test that a silent board whose ROM loader doesn't answer isn't reset"""
        robot = FakeRobot(self, board="hung")
        robot.plug()
        status, out = robot.check()
        self.assertEqual(status, esp32_check.SILENT, out)
        self.assertIn("isn't in download mode", out)
        self.assertIn("Unplug its USB cable", out)
        afters = [cmd[cmd.index("--after") + 1] for cmd in robot.esptool_runs()]
        self.assertEqual(afters, ["no_reset"])

    def test_still_silent_after_the_reset_is_reported(self):
        """Test that a board still silent after the watchdog reset fails, after waiting for it"""
        robot = FakeRobot(self, board="download")
        robot.after_reset = "download"
        robot.plug()
        status, out = robot.check()
        self.assertEqual(status, esp32_check.SILENT, out)
        self.assertIn("still silent", out)
        self.assertGreaterEqual(robot.time, esp32_check.BACK_S)
        self.assertEqual(len(robot.esptool_runs()), 2)

    def test_back_on_a_port_the_container_lacks(self):
        """Test that a board back as ttyACM1, which the container has no node for, asks for a
        restart of the container"""
        robot = FakeRobot(self, board="download")
        robot.comes_back_as = ("ttyACM1", False)
        robot.plug()
        status, out = robot.check()
        self.assertEqual(status, esp32_check.MOVED, out)
        self.assertIn("ttyACM1", out)
        self.assertIn("restarted", out)

    def test_back_on_a_new_port_the_container_has(self):
        """Test that a board back as ttyACM1 is listened to there"""
        robot = FakeRobot(self, board="download")
        robot.comes_back_as = ("ttyACM1", True)
        robot.plug()
        status, out = robot.check()
        self.assertEqual(status, esp32_check.TALKING, out)
        self.assertIn("ttyACM1", out)
        self.assertEqual(robot.opened[-1], "ttyACM1")

    def test_already_on_a_port_the_container_lacks(self):
        """Test that a board sysfs shows on a port missing from the container's /dev isn't opened"""
        robot = FakeRobot(self)
        robot.plug("ttyACM1", node=False)
        open(os.path.join(robot.dev, "ttyACM0"), "w").close()  # the node left from before
        status, out = robot.check()
        self.assertEqual(status, esp32_check.MOVED, out)
        self.assertEqual(robot.opened, [])
        self.assertEqual(robot.commands, [])

    def test_com_socket_only(self):
        """Test that a cable in the COM socket is named, and nothing is opened or reset"""
        robot = FakeRobot(self)
        robot.plug(ids=COM)
        status, out = robot.check()
        self.assertEqual(status, esp32_check.NO_BOARD, out)
        self.assertIn("COM socket", out)
        self.assertEqual(robot.opened, [])
        self.assertEqual(robot.commands, [])

    def test_no_board(self):
        """Test that no board on USB is reported as such"""
        robot = FakeRobot(self)
        status, out = robot.check()
        self.assertEqual(status, esp32_check.NO_BOARD, out)
        self.assertIn("not on USB", out)

    def test_a_port_in_use_is_left_alone(self):
        """Test that a port another program has open is neither listened to nor reset"""
        for holder, says in (("python3 /tmp/motor-fw/wheel_test.py watch", "wheel_test.py"),
                             ("/usr/bin/python3 diffdrive_node --ros-args", "running stack")):
            robot = FakeRobot(self, board="download")
            robot.plug()
            robot.hold(os.path.join(robot.dev, "ttyACM0"), holder)
            status, out = robot.check()
            self.assertEqual(status, esp32_check.BUSY, out)
            self.assertIn(says, out)
            self.assertEqual(robot.opened, [])
            self.assertEqual(robot.commands, [])

    def test_missing_esptool_is_installed_first(self):
        """Test that esptool is installed as FIRST_DRIVE.md does before it's needed"""
        robot = FakeRobot(self, board="download", esptool_installed=False)
        robot.plug()
        status, out = robot.check()
        self.assertEqual(status, esp32_check.TALKING, out)
        pip_dir = os.path.join(robot.esptool_dir, "pip")
        (first, _), (second, second_kwargs) = robot.commands[:2]
        self.assertEqual(first, ["pip3", "install", "-q", "--target", pip_dir, "pip"])
        self.assertEqual(second, [sys.executable, "-m", "pip", "install", "-q", "--no-deps",
                                  "--target", os.path.join(robot.esptool_dir, "lib"),
                                  "esptool==4.9.0", "intelhex"])
        self.assertEqual(second_kwargs["env"]["PYTHONPATH"], pip_dir)
        self.assertEqual(len(robot.esptool_runs()), 2)

    def test_a_failed_install_stops_before_esptool(self):
        """Test that the check fails, and resets nothing, when esptool can't be installed"""
        robot = FakeRobot(self, board="download", esptool_installed=False)
        robot.pip_ok = False
        robot.plug()
        status, out = robot.check()
        self.assertEqual(status, esp32_check.SILENT, out)
        self.assertIn("couldn't install esptool", out)
        self.assertEqual(robot.esptool_runs(), [])


class TestListen(unittest.TestCase):
    """Test how the check opens the port and counts lines"""

    def test_the_port_is_opened_as_the_bridge_opens_it(self):
        """Test that the check opens the port with the bridge's settings, which don't reset the
        board"""
        calls = []
        fake_serial = types.ModuleType("serial")
        fake_serial.Serial = lambda *args, **kwargs: calls.append((args, kwargs))
        with mock.patch.dict(sys.modules, {"serial": fake_serial}):
            esp32_check.open_like_the_bridge("/dev/ttyACM0")
        self.assertEqual(calls, [(("/dev/ttyACM0", 115200), {"timeout": 0.01})])
        bridge = os.path.join(REPO_ROOT, "src", "jetson_bot_diffdrive", "jetson_bot_diffdrive",
                              "diffdrive_node.py")
        with open(bridge) as f:
            self.assertIn("serial.Serial(port, self.baud, timeout=0.01)", f.read())

    def test_lines_split_across_reads_are_counted(self):
        """Test that lines arriving in pieces count once each, and other lines not at all"""
        chunks = [b"e 1 2 3\r", b"\ni 0.1 0.2 -9.8 0 0", b" 0\r\ne 2 3 2", b"0003\r\nLLC_READY\r\n",
                  b"d fault L no_counts\r\n", b"e 3 4 40006\r\n"]
        e_lines, i_lines = esp32_check.listen(
            "/dev/ttyACM0", 0.01, lambda port: FakePort(lambda: chunks.pop(0) if chunks else b""))
        self.assertEqual((e_lines, i_lines), (3, 1))


if __name__ == "__main__":
    unittest.main(verbosity=2)
