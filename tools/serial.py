#!/usr/bin/env python3
"""Record serial output and optionally send commands. Standard library only.

    tools/serial.py /dev/cu.usbserial-XXXX --seconds 10 --log out.log
    tools/serial.py PORT --send 4:"ramp left fwd" --send 20:stop --seconds 25

--send takes SECONDS:COMMAND. Opening the port may or may not reset the board;
--reset does it reliably (macOS).
"""
import argparse, fcntl, os, select, struct, sys, termios, time

parser = argparse.ArgumentParser()
parser.add_argument("port")
parser.add_argument("--seconds", type=float, default=10)
parser.add_argument("--send", action="append", default=[])
parser.add_argument("--log")
parser.add_argument("--reset", action="store_true")
args = parser.parse_args()

queue = sorted((float(s.split(":", 1)[0]), s.split(":", 1)[1]) for s in args.send)
fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
attributes = termios.tcgetattr(fd)
attributes[0] = attributes[1] = attributes[3] = 0
attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
attributes[4] = attributes[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, attributes)

def modem_lines(request, bits):
    fcntl.ioctl(fd, request, struct.pack("I", bits))

if args.reset:
    SET, CLEAR, DTR, RTS = 0x8004746C, 0x8004746B, 0x002, 0x004
    modem_lines(CLEAR, DTR)  # GPIO0 high: boot the application
    modem_lines(SET, RTS)    # EN low
    time.sleep(0.1)
    termios.tcflush(fd, termios.TCIFLUSH)
    modem_lines(CLEAR, RTS)

log = open(args.log, "wb", buffering=0) if args.log else None  # survives being killed
start = time.time()
try:
    while time.time() - start < args.seconds:
        if queue and time.time() - start >= queue[0][0]:
            os.write(fd, (queue.pop(0)[1] + "\n").encode())
        if select.select([fd], [], [], 0.05)[0]:
            data = os.read(fd, 4096)
            if log:
                log.write(data)
            sys.stdout.buffer.write(data)
            sys.stdout.flush()
finally:
    os.close(fd)
