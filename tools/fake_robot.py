"""
Pretend to be the ESP32 robot over the network (same UDP protocol as the
firmware), using the simulator for physics. Use it to test the real-robot
pipeline before your hardware is ready:

    terminal 1:  python -m gridmap robot
    terminal 2:  python tools/fake_robot.py            (same computer)
             or  python tools/fake_robot.py --server 192.168.1.50   (another computer)
"""
import argparse
import json
import os
import socket
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from gridmap.config import Config            # noqa: E402
from gridmap.simulator import SimRobot       # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--server", default="127.0.0.1", help="laptop IP running `python -m gridmap robot`")
    ap.add_argument("--server-port", type=int, default=4210)
    ap.add_argument("--local-port", type=int, default=4211)
    ap.add_argument("--seed", type=int, default=7)
    args = ap.parse_args()

    sim = SimRobot(Config(), seed=args.seed)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", args.local_port))
    sock.setblocking(False)
    dest = (args.server, args.server_port)
    last_cmd = 0.0
    t_start = time.monotonic()
    boot_ms = 123456                       # robot clock doesn't start at 0
    print(f"fake robot -> {dest}, listening on {args.local_port}. Ctrl+C to stop.")
    try:
        while True:
            # commands from the laptop
            while True:
                try:
                    data, _ = sock.recvfrom(256)
                except BlockingIOError:
                    break
                for line in data.decode().splitlines():
                    if line.startswith("D,"):
                        _, l, r = line.split(",")
                        sim.set_drive(int(l), int(r))
                        last_cmd = time.monotonic()
                    elif line.startswith("S"):
                        sim.set_drive(0, 0)
            if time.monotonic() - last_cmd > 0.7:   # same watchdog as firmware
                sim.set_drive(0, 0)
            # physics in real time
            target = time.monotonic() - t_start
            while sim.t < target:
                for p in sim.step(0.02):
                    p = dict(p)
                    p["t"] += boot_ms
                    p.pop("truth", None)
                    sock.sendto(json.dumps(p, separators=(",", ":")).encode(), dest)
            time.sleep(0.005)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
