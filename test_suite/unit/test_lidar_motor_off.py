"""
Lidar Motor Holder Tests
Checks tools/lidar_motor_off.py against a made-up /dev and sysfs and a stand-in for the lidar's
port, so no lidar is needed: it holds the port, lets go when the CP2102 drops off USB, and holds
it again when the lidar comes back, making the port's node where the container has none
"""
import contextlib
import importlib.util
import io
import os
import shutil
import stat
import tempfile
import unittest
from unittest import mock

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
_spec = importlib.util.spec_from_file_location(
    "lidar_motor_off", os.path.join(REPO_ROOT, "tools", "lidar_motor_off.py"))
lidar_motor_off = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(lidar_motor_off)

LIDAR = ("10c4", "ea60", "CP2102 USB to UART Bridge Controller")
CH340 = ("1a86", "7523", "USB Serial")


class Killed(Exception):
    """Stands in for the kill that ends the holder, when a test has seen enough"""


class FakeLidar:
    """The open port the holder gets"""

    def __init__(self, robot, port):
        self.robot = robot
        self.port = port

    def fileno(self):
        return 3

    def close(self):
        self.robot.events.append(("close", os.path.basename(self.port)))


class FakeRobot:
    """The container's /dev and sysfs, the lidar on USB, and what the holder does to them.

    usb is a list of steps, each run by the holder's wait for its port to go: a function that
    changes what's on USB, as a drop-out does. Without steps left, the wait ends the holder.
    """

    def __init__(self, test, in_container=True):
        self.root = tempfile.mkdtemp()
        test.addCleanup(shutil.rmtree, self.root)
        self.dev = os.path.join(self.root, "dev")
        self.sys_class_tty = os.path.join(self.root, "sys", "class", "tty")
        os.makedirs(self.dev)
        os.makedirs(self.sys_class_tty)
        self.in_container = in_container
        self.usb_number = 0
        self.usb = []
        self.events = []
        self.open_errors = []  # an OSError for each of the next opens, None for one that works
        self.in_use_by = []
        self.sleeps = 0
        self.on_sleep = None  # called with the sleep count, to change what's on USB while waiting

    def plug(self, tty, ids=LIDAR, node=True):
        """Show a usb-serial device in sysfs, and its node in /dev if the container has it"""
        self.usb_number += 1
        usb = os.path.join(self.root, "sys", "devices", "usb1", f"1-2.{self.usb_number}")
        port = os.path.join(usb, f"1-2.{self.usb_number}:1.0", tty)
        os.makedirs(port)
        for attr, value in zip(("idVendor", "idProduct", "product"), ids):
            with open(os.path.join(usb, attr), "w") as f:
                f.write(value + "\n")
        os.makedirs(os.path.join(self.sys_class_tty, tty))
        os.symlink(port, os.path.join(self.sys_class_tty, tty, "device"))
        with open(os.path.join(self.sys_class_tty, tty, "dev"), "w") as f:
            f.write(f"188:{tty[len('ttyUSB'):]}\n")
        if node:
            self.make_node_file(tty)

    def unplug(self, tty):
        """Take a device off USB: sysfs loses it, the container's /dev keeps its node"""
        shutil.rmtree(os.path.join(self.sys_class_tty, tty))

    def make_node_file(self, tty):
        open(os.path.join(self.dev, tty), "w").close()  # stands in for the device node

    def open_port(self, port):
        self.events.append(("open", os.path.basename(port)))
        error = self.open_errors.pop(0) if self.open_errors else None
        if error:
            raise error
        return FakeLidar(self, port)

    def wait_gone(self, lidar, tty, sys_class_tty):
        self.events.append(("wait", tty))
        if not self.usb:
            raise Killed()
        self.usb.pop(0)()

    def make(self, port, tty, sys_class_tty):
        self.events.append(("make", tty))
        self.make_node_file(tty)

    def holders(self, port):
        return list(self.in_use_by)

    def sleep(self, seconds):
        self.sleeps += 1
        if self.on_sleep:
            self.on_sleep(self.sleeps)

    def run(self):
        """Run the holder until it returns or a test's steps run out: (status, printed)"""
        out = io.StringIO()
        status = None
        with contextlib.redirect_stdout(out):
            try:
                status = lidar_motor_off.run(
                    dev=self.dev, sys_class_tty=self.sys_class_tty,
                    in_container=self.in_container, open_port=self.open_port,
                    wait_gone=self.wait_gone, holders=self.holders, make=self.make,
                    sleep=self.sleep)
            except Killed:
                pass
        return status, out.getvalue()

    def opened(self):
        return [tty for event, tty in self.events if event == "open"]

    def made(self):
        return [tty for event, tty in self.events if event == "make"]


class TestLidarMotorHolder(unittest.TestCase):
    """Test that the holder holds the lidar's port, and holds it again after a drop-out"""

    def test_the_lidar_is_held_until_killed(self):
        """Test that the holder opens the CP2102's port, not the CH340 before it, and waits"""
        robot = FakeRobot(self)
        robot.plug("ttyUSB0", CH340)
        robot.plug("ttyUSB1")
        status, out = robot.run()
        self.assertIsNone(status)
        self.assertEqual(robot.events, [("open", "ttyUSB1"), ("wait", "ttyUSB1")])
        self.assertIn("stopped, holding", out)
        self.assertIn("ttyUSB1 (10c4:ea60 CP2102 USB to UART Bridge Controller)", out)

    def test_no_lidar_leaves_nothing_held(self):
        """Test that without a CP2102 on USB nothing is opened"""
        robot = FakeRobot(self)
        robot.plug("ttyUSB0", CH340)
        self.assertEqual(robot.run(), (0, "Lidar motor: no lidar on USB\n"))
        self.assertEqual(robot.events, [])

    def test_a_port_in_use_is_left_alone(self):
        """Test that a port the lidar driver has is left to it"""
        robot = FakeRobot(self)
        robot.plug("ttyUSB0")
        robot.in_use_by = ["/opt/ros/humble/lib/rplidar_ros/rplidar_composition --ros-args"]
        status, out = robot.run()
        self.assertEqual(status, 0)
        self.assertIn("left as it is", out)
        self.assertEqual(robot.opened(), [])

    def test_a_first_open_that_fails_ends_the_holder(self):
        """Test that a port that can't be opened at the start is reported, with status 1"""
        robot = FakeRobot(self)
        robot.plug("ttyUSB0")
        robot.open_errors = [OSError(13, "Permission denied")]
        status, out = robot.run()
        self.assertEqual(status, 1)
        self.assertIn("couldn't open", out)

    def test_the_overnight_dropout_is_held_again_under_its_new_name(self):
        """Test the drop-out of 2026-12-03: the CP2102 back as ttyUSB1, with no node for it"""
        robot = FakeRobot(self)
        robot.plug("ttyUSB0")

        def dropout():
            robot.unplug("ttyUSB0")
            robot.plug("ttyUSB1", node=False)  # the container's /dev is a copy from its start

        robot.usb = [dropout]
        status, out = robot.run()
        self.assertEqual(robot.events, [
            ("open", "ttyUSB0"), ("wait", "ttyUSB0"), ("close", "ttyUSB0"),
            ("make", "ttyUSB1"), ("open", "ttyUSB1"), ("wait", "ttyUSB1")])
        self.assertIn("ttyUSB0 dropped off USB, so the motor runs", out)
        self.assertIn("made", out)
        self.assertIn("stopped again, holding", out)

    def test_a_dropout_back_under_its_old_name_needs_no_node(self):
        """Test that the lidar back under the name the container has is just held again"""
        robot = FakeRobot(self)
        robot.plug("ttyUSB0")

        def dropout():
            robot.unplug("ttyUSB0")
            robot.plug("ttyUSB0", node=False)  # the node from the container's start is still there

        robot.usb = [dropout, dropout]
        robot.run()
        self.assertEqual(robot.opened(), ["ttyUSB0", "ttyUSB0", "ttyUSB0"])
        self.assertEqual(robot.made(), [])

    def test_the_lidar_is_waited_for_while_off_usb(self):
        """Test that the holder keeps looking while the lidar is off USB"""
        robot = FakeRobot(self)
        robot.plug("ttyUSB0")
        robot.usb = [lambda: robot.unplug("ttyUSB0")]
        robot.on_sleep = lambda n: n == 5 and robot.plug("ttyUSB1", node=False)
        robot.run()
        self.assertEqual(robot.sleeps, 5)
        self.assertEqual(robot.opened(), ["ttyUSB0", "ttyUSB1"])

    def test_on_the_host_udev_makes_the_node(self):
        """Test that outside a container the holder makes no node, and waits for udev's"""
        robot = FakeRobot(self, in_container=False)
        robot.plug("ttyUSB0")

        def dropout():
            robot.unplug("ttyUSB0")
            robot.plug("ttyUSB1", node=False)

        robot.usb = [dropout]
        robot.on_sleep = lambda n: n == 3 and robot.make_node_file("ttyUSB1")
        robot.run()
        self.assertEqual(robot.made(), [])
        self.assertEqual(robot.sleeps, 3)
        self.assertEqual(robot.opened(), ["ttyUSB0", "ttyUSB1"])

    def test_an_open_that_fails_after_a_dropout_is_tried_again(self):
        """Test that a port not ready yet after a drop-out is opened again, and said once"""
        robot = FakeRobot(self)
        robot.plug("ttyUSB0")
        robot.usb = [lambda: None]  # the port reads end-of-file, and the lidar is back at once
        robot.open_errors = [None, OSError(19, "No such device"), OSError(19, "No such device")]
        status, out = robot.run()
        self.assertEqual(robot.opened(), ["ttyUSB0"] * 4)
        self.assertEqual(out.count("yet"), 1)
        self.assertIn("stopped again, holding", out)


class TestWaitUntilGone(unittest.TestCase):
    """Test that the wait ends when the held port reads end-of-file or sysfs loses it"""

    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.root)
        os.makedirs(os.path.join(self.root, "ttyUSB0"))

    def wait(self, reads, readable=True):
        """Wait on a port whose reads give the listed results, and count the reads"""
        reads = list(reads)
        count = []

        def read(fd, size):
            count.append(fd)
            result = reads.pop(0)
            if isinstance(result, Exception):
                raise result
            return result

        lidar_motor_off.wait_until_gone(
            FakeLidar(None, "/dev/ttyUSB0"), "ttyUSB0", self.root,
            wait=lambda r, w, x, timeout: (r if readable else [], [], []), read=read)
        return len(count)

    def test_end_of_file_ends_the_wait(self):
        """Test that bytes are read past, and end-of-file ends the wait"""
        self.assertEqual(self.wait([b"\xa5", b"x", b""]), 3)

    def test_a_read_error_ends_the_wait(self):
        """Test that an error from the port ends the wait"""
        self.assertEqual(self.wait([OSError(5, "Input/output error")]), 1)

    def test_sysfs_losing_the_port_ends_the_wait(self):
        """Test that the wait ends when sysfs loses the port, though it reads nothing"""
        os.rmdir(os.path.join(self.root, "ttyUSB0"))
        self.assertEqual(self.wait([], readable=False), 0)


class TestMakeNode(unittest.TestCase):
    """Test that the holder makes the node Docker would have made"""

    def test_the_node_has_sysfs_numbers(self):
        """Test a character device with the tty's numbers, readable and writable by dialout"""
        root = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, root)
        os.makedirs(os.path.join(root, "ttyUSB1"))
        with open(os.path.join(root, "ttyUSB1", "dev"), "w") as f:
            f.write("188:1\n")
        with mock.patch.object(lidar_motor_off.os, "mknod") as mknod, \
                mock.patch.object(lidar_motor_off.os, "chmod") as chmod, \
                mock.patch.object(lidar_motor_off.os, "chown"):
            lidar_motor_off.make_node("/dev/ttyUSB1", "ttyUSB1", root)
        mknod.assert_called_once_with("/dev/ttyUSB1", stat.S_IFCHR | 0o660, os.makedev(188, 1))
        chmod.assert_called_once_with("/dev/ttyUSB1", 0o660)


if __name__ == "__main__":
    unittest.main()
