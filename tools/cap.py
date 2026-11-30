#!/usr/bin/env python3
"""Capture serial output from the Clockulator board, resetting by default.

Why this exists: on macOS, opening /dev/cu.* does not reset an ESP32, so a
serial monitor attached after power-up misses everything printed during boot,
which is exactly where most failures show up. By default this opens the port,
pulses the reset line the way esptool's auto-reset does, throws away stale
buffered bytes so output from an earlier boot cannot interleave, and streams
what the board prints.

Pass --no-reset (-n) to attach passively without restarting the board (for
example, to watch a scheduled daily sync).

Close the Arduino IDE's Serial Monitor first. It holds the port exclusively.

No pyserial needed: termios and ioctl are enough.

Usage: tools/cap.py [--no-reset|-n] [seconds] [port]   (or set CLOCKULATOR_PORT)
"""
import argparse
import codecs
import fcntl
import glob
import os
import select
import struct
import sys
import termios
import time

# Same preference as flash.sh: the CH340 bridge carries Serial, native USB does not.
PORT_PATTERNS = ["/dev/cu.wchusbserial*", "/dev/cu.usbserial*", "/dev/ttyUSB*",
                 "/dev/cu.usbmodem*", "/dev/ttyACM*"]


def find_port():
    for pattern in PORT_PATTERNS:
        hits = sorted(glob.glob(pattern))
        if hits:
            return hits[0]
    return None


def set_lines(fd, set_bits, clear_bits):
    cur = struct.unpack("I", fcntl.ioctl(fd, termios.TIOCMGET, struct.pack("I", 0)))[0]
    fcntl.ioctl(fd, termios.TIOCMSET, struct.pack("I", (cur | set_bits) & ~clear_bits))


def parse_args(argv):
    p = argparse.ArgumentParser(description="Capture Clockulator serial output.")
    p.add_argument("-n", "--no-reset", action="store_true",
                   help="attach without resetting the board")
    p.add_argument("seconds", nargs="?", type=float, default=10.0,
                   help="capture duration in seconds (default: 10)")
    p.add_argument("port", nargs="?", default=None,
                   help="serial device path (default: CLOCKULATOR_PORT or auto-detect)")
    return p.parse_args(argv)


def main():
    args = parse_args(sys.argv[1:])
    port = args.port or os.environ.get("CLOCKULATOR_PORT") or find_port()
    if not port:
        sys.exit("no serial port found: pass one, or set CLOCKULATOR_PORT")

    decoder = codecs.getincrementaldecoder("utf-8")("replace")
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        cflag = (attrs[2] | termios.CREAD | termios.CLOCAL | termios.CS8) \
            & ~(termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW,
                          [0, 0, cflag, 0, termios.B115200, termios.B115200, attrs[6]])

        if not args.no_reset:
            # Auto-reset: hold DTR low so the chip boots normally rather than into
            # the bootloader, then pulse RTS, which drives EN.
            dtr, rts = termios.TIOCM_DTR, termios.TIOCM_RTS
            set_lines(fd, 0, dtr | rts)
            time.sleep(0.10)
            set_lines(fd, rts, 0)
            time.sleep(0.15)
            set_lines(fd, 0, rts)
            time.sleep(0.05)
            termios.tcflush(fd, termios.TCIFLUSH)

        end = time.time() + args.seconds
        while time.time() < end:
            ready, _, _ = select.select([fd], [], [], 0.2)
            if ready:
                try:
                    chunk = os.read(fd, 4096)
                except BlockingIOError:
                    continue
                if chunk:
                    sys.stdout.write(decoder.decode(chunk, final=False))
                    sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        tail = decoder.decode(b"", final=True)
        if tail:
            sys.stdout.write(tail)
            sys.stdout.flush()
        os.close(fd)


if __name__ == "__main__":
    main()
