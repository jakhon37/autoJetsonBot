# Copyright 2026 NODIROV JAKHONGIR
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Find the motor board's and the lidar's serial ports, for launch, the bridge, robot.sh and tools.

It imports no ROS, so all three can share it. Both of the ESP32-S3's USB sockets show up as
/dev/ttyACM*, but the firmware talks only on the native one, next to the RGB LED (Espressif's USB
JTAG/serial unit, 303a:1001). The one marked COM is a CH343 (1a86:55d3), where it sends nothing.
From 2026-11-11 to 11-23 the cable sat in the COM socket and the bridge connected to it without a
word, so the 2026-11-17 run got no wheel or IMU data. The robot's container has no
/dev/serial/by-id, so the USB IDs come from sysfs as well.
"""
import os

LIDAR_USB_ID = '10c4:ea60'  # the RPLidar A1's USB adapter, a Silicon Labs CP2102
SERIAL_PREFIXES = ('ttyUSB', 'ttyACM')  # USB serial ports: usb-serial adapters and CDC ACM boards


def serial_by_id(dev='/dev'):
    """Return {name: device path} from /dev/serial/by-id, or {} where there's none."""
    root = os.path.join(dev, 'serial', 'by-id')
    mapping = {}
    if os.path.isdir(root):
        for name in sorted(os.listdir(root)):
            mapping[name] = os.path.realpath(os.path.join(root, name))
    return mapping


def read_usb_id(tty, sys_class_tty='/sys/class/tty'):
    """Return a tty's USB vendor:product and product name from sysfs, or '' if unknown."""
    path = os.path.realpath(os.path.join(sys_class_tty, tty, 'device'))
    for _ in range(3):  # the USB device is the interface's parent, one more level for ttyUSB
        if os.path.isfile(os.path.join(path, 'idVendor')):
            values = []
            for attr in ('idVendor', 'idProduct', 'product'):
                try:
                    with open(os.path.join(path, attr), 'r', errors='replace') as f:
                        values.append(f.read().strip())
                except OSError:
                    values.append('')
            return '{}:{} {}'.format(*values).strip()
        path = os.path.dirname(path)
    return ''


def esp32_socket(by_id_name, usb_id):
    """Say which of the motor board's USB sockets a serial device is: 'native', 'com' or ''."""
    vendor = usb_id.split(':')[0]
    name = by_id_name.lower()
    if vendor == '303a' or 'espressif' in name or 'jtag_serial' in name:
        return 'native'
    if vendor == '1a86' or any(s in name for s in ('1a86', 'qinheng', 'wch', 'usb_single_serial')):
        return 'com'
    return ''


def find_esp32_port(dev='/dev', sys_class_tty='/sys/class/tty'):
    """
    Return the motor board's port, a name for it, and its socket: 'native', 'com' or ''.

    Takes the native socket first, then the COM socket, which callers warn about, then any other
    ttyACM, and never a ttyUSB, where the lidar's CP2102 and CH340 boards sit.
    """
    by_id = {}
    for name, path in serial_by_id(dev).items():
        by_id.setdefault(path, name)
    try:
        ports = {os.path.realpath(os.path.join(dev, n)) for n in os.listdir(dev)
                 if n.startswith('ttyACM')}
    except OSError:
        ports = set()
    ports.update(p for p in by_id if os.path.basename(p).startswith('ttyACM'))
    rank = {'native': 0, 'com': 1, '': 2}
    found = []
    for path in sorted(ports):
        if not os.path.exists(path):
            continue
        usb_id = read_usb_id(os.path.basename(path), sys_class_tty)
        socket = esp32_socket(by_id.get(path, ''), usb_id)
        found.append((rank[socket], path, by_id.get(path) or usb_id or path, socket))
    if not found:
        return None, None, ''
    _, path, name, socket = min(found)
    return path, name, socket


def find_lidar_port(dev='/dev', sys_class_tty='/sys/class/tty'):
    """
    Return the lidar's port and a name for it, or (None, None).

    Only the RPLidar's CP2102 adapter, by its /dev/serial/by-id name or by its USB ID in sysfs,
    never just the first ttyUSB: robot.sh holds this port's DTR line to stop the lidar's motor,
    and held on a CH340 like the ESP32-CAM's programmer, DTR keeps that board in reset.
    """
    for name, path in serial_by_id(dev).items():
        low = name.lower()
        if ('cp210' in low or 'silicon_labs' in low) and os.path.exists(path):
            return path, name
    try:
        ttys = sorted(n for n in os.listdir(dev) if n.startswith('ttyUSB'))
    except OSError:
        ttys = []
    for tty in ttys:
        usb_id = read_usb_id(tty, sys_class_tty)
        if usb_id.startswith(LIDAR_USB_ID):
            return os.path.join(dev, tty), usb_id
    return None, None


def lidar_tty(sys_class_tty='/sys/class/tty'):
    """
    Return the tty the kernel gave the lidar's CP2102, from sysfs, or None.

    Unlike find_lidar_port, it needs no node in /dev, so it finds the lidar that a stale /dev
    has no node for.
    """
    try:
        names = sorted(n for n in os.listdir(sys_class_tty) if n.startswith('ttyUSB'))
    except OSError:
        return None
    for name in names:
        if read_usb_id(name, sys_class_tty).startswith(LIDAR_USB_ID):
            return name
    return None


def has_device(tty, sys_class_tty='/sys/class/tty'):
    """Return whether the kernel has a port by this name now, so a node for it leads somewhere."""
    return os.path.isdir(os.path.join(sys_class_tty, tty))


def stale_serial_ports(dev='/dev', sys_class_tty='/sys/class/tty'):
    """
    Return the USB serial ports a stale /dev gets wrong, as (missing, dead) lists of names.

    missing are the kernel's ports that dev has no node for, and dead are the nodes in dev with
    no port behind them. The robot's container's /dev is a copy made when it started, and a
    board that drops off USB while its port is open comes back under the next free name. So the
    copy lacks the new name and keeps the old one, as on 2026-12-03, when the lidar's CP2102 came
    back as ttyUSB1 while tools/lidar_motor_off.py held ttyUSB0. Names are enough, since a ttyUSB
    or ttyACM name always has the same device number. Unreadable directories give ([], []).
    """
    try:
        live = {n for n in os.listdir(sys_class_tty) if n.startswith(SERIAL_PREFIXES)}
        nodes = {n for n in os.listdir(dev) if n.startswith(SERIAL_PREFIXES)}
    except OSError:
        return [], []
    return sorted(live - nodes), sorted(nodes - live)


def lidar_moved_warning(dev='/dev', sys_class_tty='/sys/class/tty'):
    """Say that the lidar is on a port this container has no node for, and what to do, or ''."""
    tty = lidar_tty(sys_class_tty)
    if tty is None or os.path.exists(os.path.join(dev, tty)):
        return ''
    return (f'the lidar is on {tty}, but this container has no {os.path.join(dev, tty)}: its '
            '/dev is a copy made when it started. Restart it (./robot.sh stop f), then launch '
            'again.')


def port_holders(port, proc='/proc', own_pid=None):
    """
    Return the command lines of the processes that have a port open, other than this one.

    A process in another PID namespace, like the Jetson host's for the robot's container, isn't
    seen.
    """
    real = os.path.realpath(port)
    own_pid = os.getpid() if own_pid is None else own_pid
    found = []
    for pid in filter(str.isdigit, os.listdir(proc)):
        if int(pid) == own_pid:
            continue
        try:
            fds = os.listdir(os.path.join(proc, pid, 'fd'))
        except OSError:
            continue
        for fd in fds:
            try:
                if os.path.realpath(os.path.join(proc, pid, 'fd', fd)) != real:
                    continue
                with open(os.path.join(proc, pid, 'cmdline'), 'rb') as f:
                    found.append(f.read().replace(b'\0', b' ').decode(errors='replace').strip())
            except OSError:
                continue
            break
    return found


def com_socket_warning(port, name):
    """Say that the motor board's cable is in its COM socket, and what to do about it."""
    return (f"the ESP32's cable is in its COM socket ({port}, {name}). The firmware sends "
            "nothing there, so no wheel or IMU data will come. Move the cable to the native USB "
            "socket next to the RGB LED, then restart the container (./robot.sh stop f) and "
            "start again.")
