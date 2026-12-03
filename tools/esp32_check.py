#!/usr/bin/env python3
"""Check that the ESP32-S3 motor board is talking, and wake it if it sits in ROM download mode.

The firmware sends an `e` line every 20 ms, and an `i` line with each while the IMU answers,
without being asked. So a board that sends nothing for a second isn't running its firmware. After
power-ups on 2026-11-09, 11-23 and 12-03 it sat silent in its ROM download mode instead, and a
launch then runs without wheel or IMU data. ./robot.sh runs this in the container before each
hardware launch, and as ./robot.sh esp32-reset.

It opens the port as the bridge does and sends nothing, which doesn't reset the board. Only when
it hears no lines, and with --recover, does it ask the ROM loader for the chip's MAC address
without a reset. An answer means download mode. The same with esptool's --after watchdog_reset
then restarts the chip through its RTC watchdog, which reads the boot pins again and starts the
firmware. Neither writes to the board's flash.

Exit status: 0 talking, 1 silent, 2 no motor board on its native USB socket, 3 the board is on a
port this container has no device node for, so the container must be restarted, 4 another program
has the port open.
"""
import argparse
import os
import re
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                'src', 'jetson_bot_diffdrive'))
from jetson_bot_diffdrive.odometry import parse_encoder_line  # noqa: E402
from jetson_bot_diffdrive.serial_ports import (  # noqa: E402
    com_socket_warning, esp32_socket, find_esp32_port, port_holders, read_usb_id)

TALKING, SILENT, NO_BOARD, MOVED, BUSY = 0, 1, 2, 3, 4

LISTEN_S = 1.0
# A running firmware sends about 50 e lines a second. Bytes left over in the board's USB buffer
# from before it stopped hold at most one or two.
MIN_E_LINES = 5
BACK_S = 15.0  # how long the board has to come back on USB and talk after the watchdog reset
ESPTOOL_DIR = '/tmp/esptool'  # where MOTOR-ESP32S3's docs/FIRST_DRIVE.md installs esptool 4.9.0
LOG = '/tmp/esp32_check.log'


def say(text):
    print(f'Motor board: {text}', flush=True)


def native_board_tty(sys_class_tty='/sys/class/tty'):
    """Return the tty the kernel gave the board's native USB socket, from sysfs, or None.

    The container's /dev is a copy made when it started, so when the board comes back from a reset
    on a new number, only sysfs has it.
    """
    try:
        names = sorted(n for n in os.listdir(sys_class_tty) if n.startswith('ttyACM'))
    except OSError:
        return None
    for name in names:
        if esp32_socket('', read_usb_id(name, sys_class_tty)) == 'native':
            return name
    return None


def open_like_the_bridge(port):
    """Open the port as diffdrive_node does, which doesn't reset the board."""
    import serial
    return serial.Serial(port, 115200, timeout=0.01)


def listen(port, seconds, open_serial=open_like_the_bridge):
    """Count the e and i lines the board sends in the given seconds, sending nothing."""
    e_lines = i_lines = 0
    buf = b''
    with open_serial(port) as ser:
        end = time.monotonic() + seconds
        while True:
            buf += ser.read(512)
            *lines, buf = re.split(rb'[\r\n]', buf)
            buf = buf[-512:]  # a line is under 100 bytes
            for raw in lines:
                line = raw.decode('utf-8', errors='ignore').strip()
                if parse_encoder_line(line):
                    e_lines += 1
                elif line.lower().startswith('i '):
                    i_lines += 1
            if time.monotonic() >= end:
                return e_lines, i_lines


def talking(port, e_lines, i_lines, seconds, woken=False):
    """Return whether the board sent enough e lines to be running its firmware, and say so."""
    if e_lines < MIN_E_LINES:
        return False
    state = 'awake after the watchdog reset' if woken else 'talking'
    say(f'{state} on {port}, {e_lines} e and {i_lines} i lines in {seconds:.1f} s.')
    if i_lines == 0:
        say("no i lines: the IMU isn't answering (the LED is red), so the EKF gets no gyro. "
            'The firmware tries it again every 2 s.')
    return True


def log_run(log, cmd, result):
    with open(log, 'a') as f:
        f.write(f"\n=== {time.strftime('%Y-%m-%d %H:%M:%S')}  {' '.join(cmd)}\n")
        f.write(result)


def run_logged(run, cmd, log, timeout, **kwargs):
    """Run a command, append its output to the log, and return whether it succeeded."""
    try:
        result = run(cmd, capture_output=True, text=True, timeout=timeout, **kwargs)
    except (OSError, subprocess.SubprocessError) as exc:
        log_run(log, cmd, f'{exc}\n')
        return False
    log_run(log, cmd, f'{result.stdout}{result.stderr}exit {result.returncode}\n')
    return result.returncode == 0


def esptool_ready(esptool_dir, run, log):
    """Install esptool 4.9.0 if it's missing, as MOTOR-ESP32S3's docs/FIRST_DRIVE.md does.

    It lives in the container's /tmp, so a recreated container lacks it. The container's own pip
    can't build it, so a newer pip goes in first, and --target keeps both out of ROS's Python.
    """
    if os.path.isfile(os.path.join(esptool_dir, 'lib', 'esptool', '__init__.py')):
        return True
    say(f'esptool is missing, so installing esptool 4.9.0 into {esptool_dir} from PyPI...')
    pip_dir = os.path.join(esptool_dir, 'pip')
    if (run_logged(run, ['pip3', 'install', '-q', '--target', pip_dir, 'pip'], log, 300)
            and run_logged(run, [sys.executable, '-m', 'pip', 'install', '-q', '--no-deps',
                                 '--target', os.path.join(esptool_dir, 'lib'), 'esptool==4.9.0',
                                 'intelhex'],
                           log, 300, env=dict(os.environ, PYTHONPATH=pip_dir))):
        return True
    say(f"couldn't install esptool (see {log}). MOTOR-ESP32S3's docs/FIRST_DRIVE.md installs it.")
    return False


def esptool_read_mac(port, after, esptool_dir, run, log):
    """Ask the ROM loader for the chip's MAC address without resetting the chip first.

    It answers only in download mode. after is esptool's --after: no_reset leaves the chip in
    the ROM loader, watchdog_reset restarts it. Nothing is written to the flash.
    """
    cmd = [sys.executable, '-m', 'esptool', '--chip', 'esp32s3', '--port', port,
           '--before', 'no_reset', '--after', after, '--no-stub', 'read_mac']
    return run_logged(run, cmd, log, 60, cwd='/tmp',
                      env=dict(os.environ, PYTHONPATH=os.path.join(esptool_dir, 'lib')))


def moved(tty, port):
    say(f"it is on {tty}, but this container has no {port}: its /dev is a copy made when it "
        'started, so the container must be restarted (./robot.sh stop f).')
    return MOVED


def check(recover=False, listen_s=LISTEN_S, back_s=BACK_S, dev='/dev',
          sys_class_tty='/sys/class/tty', proc='/proc', open_serial=open_like_the_bridge,
          run=subprocess.run, sleep=time.sleep, clock=time.monotonic,
          esptool_dir=ESPTOOL_DIR, log=LOG):
    """Listen to the board and, with recover, wake it from download mode. Return the exit code."""
    tty = native_board_tty(sys_class_tty)
    if tty is None:
        port, name, socket = find_esp32_port(dev, sys_class_tty)
        if socket == 'com':
            say(com_socket_warning(port, name))
        else:
            say("not on USB: nothing shows Espressif's 303a:1001. Check the cable to its native "
                'USB socket, next to the RGB LED.')
        return NO_BOARD
    port = os.path.join(dev, tty)
    if not os.path.exists(port):
        return moved(tty, port)
    others = port_holders(port, proc)
    if others:
        if any('diffdrive' in other for other in others):
            say(f'the running stack has {port}, and ./robot.sh status shows what it receives. '
                'Stop the stack first (./robot.sh stop f) to check it here.')
        else:
            say(f'{port} is in use by {others[0][:80]}, so it was not checked. Stop that first.')
        return BUSY

    try:
        e_lines, i_lines = listen(port, listen_s, open_serial)
    except OSError as exc:
        say(f"couldn't listen on {port}: {exc}")
        return SILENT
    if talking(port, e_lines, i_lines, listen_s):
        return TALKING
    say(f"silent on {port}: {e_lines} e lines in {listen_s:.1f} s, so its firmware isn't running.")
    if not recover:
        say('It may be in its ROM download mode: ./robot.sh esp32-reset checks and wakes it.')
        return SILENT

    if not esptool_ready(esptool_dir, run, log):
        return SILENT
    say("asking its ROM loader for the chip's MAC address, without a reset...")
    if not esptool_read_mac(port, 'no_reset', esptool_dir, run, log):
        say("the ROM loader didn't answer either, so it isn't in download mode. Unplug its USB "
            f"cable for 5 s, or press its RESET button, then try again. esptool's output: {log}")
        return SILENT
    say("the ROM loader answered, so it's in download mode. Restarting it through its "
        'watchdog, which starts the firmware...')
    if not esptool_read_mac(port, 'watchdog_reset', esptool_dir, run, log):
        say(f'the watchdog reset failed (see {log}). Unplug its USB cable for 5 s, then try again.')
        return SILENT

    # The board drops off USB and comes back, as the same ttyACM unless the old one was still
    # open then, as when esptool hadn't yet closed it: then it gets the next number.
    sleep(1.0)
    deadline = clock() + back_s
    while True:
        tty = native_board_tty(sys_class_tty)
        if tty is not None:
            port = os.path.join(dev, tty)
            if not os.path.exists(port):
                return moved(tty, port)
            try:
                e_lines, i_lines = listen(port, listen_s, open_serial)
            except OSError:  # still coming back
                e_lines = i_lines = 0
            if talking(port, e_lines, i_lines, listen_s, woken=True):
                return TALKING
        if clock() >= deadline:
            break
        sleep(0.5)
    say(f'still silent {back_s:.0f} s after the watchdog reset. Unplug its USB cable for 5 s, '
        'then try again.')
    return SILENT


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n', 1)[0])
    parser.add_argument('--recover', action='store_true',
                        help='if the board is silent, confirm download mode and wake it')
    parser.add_argument('--seconds', type=float, default=LISTEN_S, help='how long to listen')
    args = parser.parse_args()
    return check(recover=args.recover, listen_s=args.seconds)


if __name__ == '__main__':
    sys.exit(main())
