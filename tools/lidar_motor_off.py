#!/usr/bin/env python3
"""Keep the RPLidar A1's motor stopped while nothing else uses the lidar.

The A1's motor runs whenever its USB adapter's DTR line is released, and the CP2102's driver
releases it whenever the port closes, so the lidar spins whenever the stack is down. This holds
the port open with DTR set, as the lidar driver's stop_motor does, until it is killed.
./robot.sh stop and ./robot.sh lidar-off start it in the container. Every launch kills it first,
so the lidar driver gets the port to itself and starts the motor again.

The CP2102 drops off USB now and then: after boots, and at 21:13 on 2026-12-03, four hours after
one. This then went on holding a port with nothing behind it, while the lidar came back as
ttyUSB1 and spun until the next launch. A port still open when its adapter comes back pushes the
adapter to the next free name, so this lets go of the port as soon as it reads end-of-file or
sysfs loses it. Then it waits for the lidar, makes its device node if this container has none
(the container's /dev is a copy made when it started, and Docker made the nodes then), and holds
it again.
"""
import grp
import os
import select
import stat
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'src', 'jetson_bot_diffdrive'))
from jetson_bot_diffdrive.serial_ports import (  # noqa: E402
    find_lidar_port, has_device, lidar_tty, port_holders, read_usb_id)

GONE_POLL_S = 1.0  # how often sysfs is asked whether the held port is still there
BACK_POLL_S = 0.2  # how often to look for the lidar while it's off USB


def say(text):
    print(f'Lidar motor: {text}', flush=True)


def open_with_dtr(port):
    """Open the port with DTR set, which stops the motor, and return it."""
    import serial
    lidar = serial.Serial()
    lidar.port = port
    lidar.baudrate = 115200
    lidar.dtr = True  # set: the motor stops, as with the lidar driver's stop_motor
    lidar.rts = False
    lidar.open()
    return lidar


def wait_until_gone(lidar, tty, sys_class_tty='/sys/class/tty', wait=select.select,
                    read=os.read, poll_s=GONE_POLL_S):
    """Return once the held port has nothing behind it: it reads end-of-file, or sysfs loses it."""
    fd = lidar.fileno()
    while True:
        readable, _, _ = wait([fd], [], [], poll_s)
        if readable:
            try:
                if not read(fd, 4096):
                    return  # end-of-file: the driver hung the port up as its adapter left
            except OSError:
                return
        if not has_device(tty, sys_class_tty):
            return


def make_node(port, tty, sys_class_tty='/sys/class/tty'):
    """Make a tty's device node at port, with the numbers sysfs gives, as Docker does."""
    with open(os.path.join(sys_class_tty, tty, 'dev'), 'r') as f:
        major, minor = (int(n) for n in f.read().split(':'))
    os.mknod(port, stat.S_IFCHR | 0o660, os.makedev(major, minor))
    os.chmod(port, 0o660)  # mknod's mode goes through the umask
    try:
        os.chown(port, 0, grp.getgrnam('dialout').gr_gid)
    except (KeyError, OSError):
        pass


def find_lidar(dev='/dev', sys_class_tty='/sys/class/tty', in_container=None, make=make_node):
    """
    Return the lidar's port and a name for it, or (None, None).

    In a container with no node for the lidar's port, it makes one. On the host, udev does.
    """
    port, name = find_lidar_port(dev, sys_class_tty)
    if port:
        return port, name
    tty = lidar_tty(sys_class_tty)
    if in_container is None:
        in_container = os.path.exists('/.dockerenv')
    if tty is None or not in_container:
        return None, None
    port = os.path.join(dev, tty)
    if not os.path.exists(port):
        make(port, tty, sys_class_tty)
        say(f"made {port}, which this container lacked: its /dev is a copy made when it started")
    return port, read_usb_id(tty, sys_class_tty)


def run(dev='/dev', sys_class_tty='/sys/class/tty', in_container=None, open_port=open_with_dtr,
        wait_gone=wait_until_gone, holders=port_holders, make=make_node, sleep=time.sleep):
    """Hold the lidar's port until killed, and hold it again each time it comes back on USB."""
    port, name = find_lidar(dev, sys_class_tty, in_container, make)
    if not port:
        say('no lidar on USB')
        return 0
    held = warned = False
    while True:
        others = holders(port)
        if others:
            say(f'left as it is, {port} is in use by {others[0][:80]}')
            return 0
        try:
            lidar = open_port(port)
        except OSError as exc:  # pyserial's SerialException is an OSError
            if not held:
                say(f"couldn't open {port}: {exc}")
                return 1
            if not warned:
                say(f"couldn't open {port} yet ({exc}), trying again")
                warned = True
        else:
            say(f"stopped{' again' if held else ''}, holding {port} ({name}) until this is killed")
            held, warned = True, False
            wait_gone(lidar, os.path.basename(port), sys_class_tty)
            try:
                lidar.close()  # at once, so the adapter can come back under the same name
            except OSError:
                pass
            say(f'{port} dropped off USB, so the motor runs until the lidar is back')
        port = None
        while port is None:
            sleep(BACK_POLL_S)
            port, name = find_lidar(dev, sys_class_tty, in_container, make)


if __name__ == '__main__':
    sys.exit(run())
