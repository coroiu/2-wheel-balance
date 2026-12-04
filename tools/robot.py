#!/usr/bin/env python3
"""Talk to the robot over Wi-Fi. Standard library only.

    tools/robot.py find
    tools/robot.py run                      # balance until Ctrl-C
    tools/robot.py console --seconds 60 --send "2:session 55" --log run.log
    tools/robot.py update image.bin

--send takes SECONDS:COMMAND. --drive takes START:SECONDS:SPEED:TURN, with
speeds in m/s. If the console armed the robot, disconnecting
stops it.
The token is read from firmware/wifi.env.
"""
import argparse, os, select, socket, sys, time

BEACON_PORT, CONTROL_PORT, UPDATE_PORT = 47800, 47801, 47802

def token():
    path = os.path.join(os.path.dirname(__file__), "..", "firmware", "wifi.env")
    for line in open(path):
        if line.startswith("ROBOT_TOKEN="):
            return line.strip().split("=", 1)[1]
    sys.exit("no ROBOT_TOKEN in firmware/wifi.env")

def find(timeout=5.0):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("", BEACON_PORT))
        end = time.time() + timeout
        while (left := end - time.time()) > 0:
            s.settimeout(left)
            try:
                data, (host, _) = s.recvfrom(64)
            except socket.timeout:
                break
            if data == b"danky":
                return host
    sys.exit("robot not found; pass --host")

def console(host, args):
    queue = [(float(s.split(":", 1)[0]), s.split(":", 1)[1]) for s in args.send]
    for move in args.drive:
        start, seconds, speed, turn = (float(v) for v in move.split(":"))
        # A request lapses on the robot, so repeat it for the whole move.
        queue += [(start + n * 0.1, f"drive {speed} {turn}") for n in range(round(seconds * 10))]
    queue.sort(key=lambda item: item[0])
    log = open(args.log, "wb", buffering=0) if args.log else None
    armed = any(c == "arm" or c.startswith("session") for _, c in queue)
    with socket.create_connection((host, CONTROL_PORT), timeout=5) as s:
        s.sendall(f"auth {token()}\n".encode())
        start = ping = time.time()
        try:
            while time.time() - start < args.seconds:
                if queue and time.time() - start >= queue[0][0]:
                    s.sendall((queue.pop(0)[1] + "\n").encode())
                if time.time() - ping >= 0.5:
                    s.sendall(b"ping\n")
                    ping = time.time()
                if select.select([s], [], [], 0.05)[0]:
                    data = s.recv(4096)
                    if not data:
                        sys.exit("robot closed the connection")
                    if log:
                        log.write(data)
                    sys.stdout.buffer.write(data)
                    sys.stdout.flush()
        except KeyboardInterrupt:
            pass
        finally:
            # Leave a session someone else started alone.
            if armed:
                try:
                    s.sendall(b"stop\n")
                except OSError:
                    pass

def update(host, path):
    image = open(path, "rb").read()
    if image[:1] != b"\xe9":
        sys.exit("not an application image; make one with `espflash save-image`")
    with socket.create_connection((host, UPDATE_PORT), timeout=30) as s:
        s.sendall(f"ota {token()} {len(image)}\n".encode())
        s.sendall(image)
        print(s.makefile().readline().strip())

parser = argparse.ArgumentParser()
parser.add_argument("--host")
commands = parser.add_subparsers(dest="command", required=True)
commands.add_parser("find")
r = commands.add_parser("run")
r.add_argument("--log")
c = commands.add_parser("console")
c.add_argument("--seconds", type=float, default=10)
c.add_argument("--send", action="append", default=[])
c.add_argument("--drive", action="append", default=[])
c.add_argument("--log")
commands.add_parser("update").add_argument("image")
args = parser.parse_args()

if args.command == "find":
    print(find())
elif args.command == "run":
    args.seconds, args.send, args.drive = float("inf"), ["0:session"], []
    console(args.host or find(), args)
elif args.command == "console":
    console(args.host or find(), args)
else:
    update(args.host or find(), args.image)
