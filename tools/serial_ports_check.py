#!/usr/bin/env python3
"""Check that this container's /dev has the USB serial ports the kernel has now.

The robot's container's /dev is a copy made when it started. A USB serial board that drops off
USB while its port is open comes back under the next free name, which the copy lacks, and its
old name stays in the copy with nothing behind it. At 21:13 on 2026-12-03 the lidar's CP2102 did
that while tools/lidar_motor_off.py held ttyUSB0: it came back as ttyUSB1, the next launch's
lidar driver opened the dead ttyUSB0 and died, and Nav2 never got a scan. ./robot.sh runs this
in the container before each hardware launch, and restarts the container, which copies /dev
again, when it exits 3. ./robot.sh status shows what it says.

Exit status: 0 the copy matches, 3 it doesn't, so the container must be restarted.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'src', 'jetson_bot_diffdrive'))
from jetson_bot_diffdrive.serial_ports import read_usb_id, stale_serial_ports  # noqa: E402

MATCHES, STALE = 0, 3


def say(text):
    print(f'Serial ports: {text}', flush=True)


def check(dev='/dev', sys_class_tty='/sys/class/tty'):
    """Say how this container's /dev differs from the kernel's ports. Return the exit code."""
    missing, dead = stale_serial_ports(dev, sys_class_tty)
    for tty in missing:
        usb_id = read_usb_id(tty, sys_class_tty)
        say(f"{tty}{f' ({usb_id})' if usb_id else ''} is on USB, but this container has no "
            f'{os.path.join(dev, tty)}.')
    for tty in dead:
        say(f'this container has {os.path.join(dev, tty)}, but nothing is behind it any more.')
    if not missing and not dead:
        return MATCHES
    say("this container's /dev is a copy made when it started, so it must be restarted "
        '(./robot.sh stop f). Hardware launches through ./robot.sh do that by themselves.')
    return STALE


if __name__ == '__main__':
    sys.exit(check())
