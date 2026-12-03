"""
Serial Ports Check Tests
Checks tools/serial_ports_check.py against a made-up /dev and sysfs, the way the robot's
container sees them before and after a board drops off USB, so no board is needed
"""
import contextlib
import importlib.util
import io
import os
import shutil
import tempfile
import unittest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
_spec = importlib.util.spec_from_file_location(
    "serial_ports_check", os.path.join(REPO_ROOT, "tools", "serial_ports_check.py"))
serial_ports_check = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(serial_ports_check)

# (USB vendor, product ID, product name) of the motor board's native socket and the lidar's CP2102
NATIVE = ("303a", "1001", "USB JTAG/serial debug unit")
LIDAR = ("10c4", "ea60", "CP2102 USB to UART Bridge Controller")


class FakeContainer:
    """The container's /dev, a copy made when it started, and sysfs, which the kernel keeps live"""

    def __init__(self, test):
        self.root = tempfile.mkdtemp()
        test.addCleanup(shutil.rmtree, self.root)
        self.dev = os.path.join(self.root, "dev")
        self.sys_class_tty = os.path.join(self.root, "sys", "class", "tty")
        os.makedirs(self.dev)
        os.makedirs(self.sys_class_tty)
        self.usb_number = 0

    def plug(self, tty, ids, node=True):
        """Show a USB serial device in sysfs, and its node in /dev if the copy has it"""
        self.usb_number += 1
        usb = os.path.join(self.root, "sys", "devices", "usb1", f"1-2.{self.usb_number}")
        interface = os.path.join(usb, f"1-2.{self.usb_number}:1.0")
        # cdc_acm's tty belongs to the USB interface, a usb-serial tty to a port below it
        device = interface if tty.startswith("ttyACM") else os.path.join(interface, tty)
        os.makedirs(device)
        for attr, value in zip(("idVendor", "idProduct", "product"), ids):
            with open(os.path.join(usb, attr), "w") as f:
                f.write(value + "\n")
        os.makedirs(os.path.join(self.sys_class_tty, tty))
        os.symlink(device, os.path.join(self.sys_class_tty, tty, "device"))
        if node:
            open(os.path.join(self.dev, tty), "w").close()

    def unplug(self, tty):
        """Take a device off USB: sysfs loses it, the copy keeps its node"""
        shutil.rmtree(os.path.join(self.sys_class_tty, tty))

    def check(self):
        """Run the check, and return its exit status and what it printed"""
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            status = serial_ports_check.check(self.dev, self.sys_class_tty)
        return status, out.getvalue()


class TestSerialPortsCheck(unittest.TestCase):
    """Test that the check passes a /dev that matches, and names what a stale one gets wrong"""

    def test_a_matching_dev_passes_quietly(self):
        """Test that the motor board and the lidar with their nodes pass, printing nothing"""
        container = FakeContainer(self)
        container.plug("ttyACM0", NATIVE)
        container.plug("ttyUSB0", LIDAR)
        self.assertEqual(container.check(), (serial_ports_check.MATCHES, ""))

    def test_the_overnight_dropout_is_caught(self):
        """Test the drop-out of 2026-12-03: the CP2102 back as ttyUSB1, the copy with ttyUSB0"""
        container = FakeContainer(self)
        container.plug("ttyACM0", NATIVE)
        container.plug("ttyUSB0", LIDAR)
        container.unplug("ttyUSB0")
        container.plug("ttyUSB1", LIDAR, node=False)
        status, out = container.check()
        self.assertEqual(status, serial_ports_check.STALE)
        self.assertIn("ttyUSB1 (10c4:ea60 CP2102 USB to UART Bridge Controller) is on USB", out)
        self.assertIn(f"has no {os.path.join(container.dev, 'ttyUSB1')}", out)
        self.assertIn(f"has {os.path.join(container.dev, 'ttyUSB0')}, but nothing is behind it",
                      out)
        self.assertIn("./robot.sh stop f", out)
        self.assertNotIn("ttyACM0", out)

    def test_a_board_plugged_in_later_is_caught(self):
        """Test that a board plugged in after the container started counts as stale"""
        container = FakeContainer(self)
        container.plug("ttyACM0", NATIVE, node=False)
        status, out = container.check()
        self.assertEqual(status, serial_ports_check.STALE)
        self.assertIn("ttyACM0 (303a:1001 USB JTAG/serial debug unit) is on USB", out)

    def test_a_board_unplugged_since_is_caught(self):
        """Test that a node whose board has gone counts as stale, so a launch can't open it"""
        container = FakeContainer(self)
        container.plug("ttyUSB0", LIDAR)
        container.unplug("ttyUSB0")
        status, out = container.check()
        self.assertEqual(status, serial_ports_check.STALE)
        self.assertIn("nothing is behind it any more", out)


if __name__ == "__main__":
    unittest.main()
