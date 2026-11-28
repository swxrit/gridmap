"""
Where the data comes from. Both sources give the App the same packets:
  {"k": "s", "t": ms, "x", "y", "th", "a": servo_rad, "r": range_m}   sonar reading
  {"k": "o", "t": ms, "x", "y", "th", "v": battery_V, "q": rssi, "b": bump}  odometry/telemetry
and accept drive commands (left_pwm, right_pwm) in -255..255.
"""
import json
import os
import socket
import time

from .simulator import SimRobot


class SimSource:
    kind = "simulated"
    name = "gridmap-sim"

    def __init__(self, cfg, seed=None, speed=1.0, world=None):
        self.sim = SimRobot(cfg, world=world, seed=seed)
        self.speed = speed
        self.dt = 0.02
        self._wall_start = None

    def connected(self):
        return True

    def truth(self):
        return tuple(self.sim.truth)

    def send_drive(self, left, right):
        self.sim.set_drive(left, right)

    def kidnap(self):
        self.sim.kidnap()

    def poll(self):
        """Advance simulated time to keep pace with the wall clock (x speed)."""
        now = time.monotonic()
        if self._wall_start is None:
            self._wall_start = now
        target = (now - self._wall_start) * self.speed
        out = []
        n = 0
        while self.sim.t < target and n < 50:
            out.extend(self.sim.step(self.dt))
            n += 1
        if n == 0:
            time.sleep(0.005)
        return out

    def close(self):
        pass


class RobotSource:
    """Talks to the ESP32 over Wi-Fi using UDP.
    The robot sends one JSON packet per line to this computer on port 4210.
    We reply with text commands to whatever address/port the robot sent from:
        D,<left>,<right>     drive (-255..255), must be repeated (watchdog 0.7 s)
        S                    stop
        W,<0|1>              servo sweep off/on
    """
    kind = "physical"
    name = "gridmap-esp32"

    KNOCK_EVERY = 3.0      # seconds between "knocks" while no robot is talking to us

    def __init__(self, listen_port=4210, robot_ip=None, robot_cmd_port=4211):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", listen_port))
        self.sock.settimeout(0.02)
        self.robot_cmd_port = robot_cmd_port
        self.robot_addr = (robot_ip, robot_cmd_port) if robot_ip else None
        self.last_rx = 0.0
        self.rx_count = 0
        self.bad_packets = 0
        self._last_knock = 0.0
        self._knock_ip, self._knock_hosts = None, []

    LAST_IP_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), ".last_robot_ip")

    def _last_robot_ip(self):
        try:
            with open(self.LAST_IP_PATH) as f:
                return f.read().strip() or None
        except OSError:
            return None

    def _remember_robot_ip(self, ip):
        if ip != self._last_robot_ip():
            try:
                with open(self.LAST_IP_PATH, "w") as f:
                    f.write(ip)
            except OSError:
                pass

    @staticmethod
    def _local_ip():
        """This computer's address on the network it would use to reach others."""
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("10.255.255.255", 1))        # sends nothing; just picks the interface
            ip = s.getsockname()[0]
            s.close()
            return ip
        except OSError:
            return None

    @staticmethod
    def _subnet_hosts(ip):
        """Every other address on our own network, using the interface's real netmask
        (a phone hotspot is often only 16 addresses; flooding 254 drowned the real packet).
        Falls back to a /24. Private networks only, at most 1022 addresses."""
        import ipaddress
        import re
        import subprocess
        a, b = (int(x) for x in ip.split(".")[:2])
        if not (a == 10 or (a == 172 and 16 <= b <= 31) or (a == 192 and b == 168)):
            return []
        prefix = 24
        try:
            out = subprocess.run(["ifconfig"], capture_output=True, text=True, timeout=2).stdout
            m = re.search(r"inet " + re.escape(ip) + r" netmask (0x[0-9a-fA-F]+|[\d.]+)", out)
            if m:
                mask = m.group(1)
                bits = int(mask, 16) if mask.startswith("0x") else int(ipaddress.IPv4Address(mask))
                prefix = bin(bits).count("1")
        except (OSError, ValueError, subprocess.SubprocessError):
            pass
        net = ipaddress.ip_network(f"{ip}/{max(prefix, 22)}", strict=False)
        return [str(h) for h in net.hosts() if str(h) != ip]

    def _knock(self):
        """The robot announces itself with a broadcast until we answer, but some routers drop
        broadcasts. So while no robot is talking to us, send a harmless stop ('S') to the
        robot's command port: first its last known address, then every address of our own
        network. Whichever address is the robot learns our address from it and starts sending."""
        targets = []
        if self.robot_addr:
            targets.append(self.robot_addr[0])
        last = self._last_robot_ip()
        if last and last not in targets:
            targets.append(last)
        ip = self._local_ip()
        if ip:
            if ip != self._knock_ip:
                self._knock_ip, self._knock_hosts = ip, self._subnet_hosts(ip)
            targets += [h for h in self._knock_hosts if h not in targets]
        for t in targets:
            try:
                self.sock.sendto(b"S\n", (t, self.robot_cmd_port))
            except OSError:
                pass

    def connected(self):
        return time.monotonic() - self.last_rx < 2.0

    def truth(self):
        return None

    def _send(self, text):
        if self.robot_addr:
            try:
                self.sock.sendto(text.encode(), self.robot_addr)
            except OSError:
                pass

    def send_drive(self, left, right):
        self._send(f"D,{int(left)},{int(right)}\n")

    def kidnap(self):
        pass  # pick the real robot up and move it instead :)

    def poll(self):
        out = []
        now = time.monotonic()
        if not self.connected() and now - self._last_knock >= self.KNOCK_EVERY:
            self._last_knock = now
            self._knock()
        for _ in range(64):
            try:
                data, addr = self.sock.recvfrom(2048)
            except socket.timeout:
                break
            except OSError:
                break
            if not self.robot_addr or self.robot_addr[0] != addr[0]:
                self._remember_robot_ip(addr[0])
            self.robot_addr = addr
            self.last_rx = time.monotonic()
            for line in data.decode(errors="replace").splitlines():
                line = line.strip()
                if not line:
                    continue
                try:
                    p = json.loads(line)
                    if p.get("k") in ("s", "o", "h"):
                        out.append(p)
                        self.rx_count += 1
                except (ValueError, TypeError):
                    self.bad_packets += 1
            self.sock.settimeout(0.0)   # drain the rest without waiting
        self.sock.settimeout(0.02)
        return out

    def close(self):
        self._send("S\n")
        self.sock.close()

