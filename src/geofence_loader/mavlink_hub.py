#!/usr/bin/env python3
"""Local MAVLink UDP/Serial multiplexer for DroneOS companion services.

Binds a single upstream PX4 MAVLink transport — either serial (/dev/pixhawk-usb on
Raspberry Pi 5) or SITL onboard UDP (127.0.0.1:14540+i <-> 127.0.0.1:14580+i per
PX4 ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink:4-5, 28) — and fans MAVLink
datagrams out to dedicated localhost UDP ports so geofence_loader, flight_spooler,
PX4 parameter tools, and ADSB_VEHICLE traffic_bridge never contend for one socket
or serial file descriptor.
"""

import argparse
import errno
import logging
import select
import socket
import sys
import threading
import time

PEER_IDLE_TIMEOUT_S = 120.0


def parse_host_port(spec):
    host, port_s = spec.rsplit(":", 1)
    return (host.strip() or "127.0.0.1", int(port_s))


class _UdpUpstream:
    def __init__(self, target_addr, bind_addr=None):
        self.target = target_addr
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if bind_addr is not None:
            self.sock.bind(bind_addr)
        self.sock.setblocking(False)

    def fileno(self):
        return self.sock.fileno()

    def recv_packets(self):
        out = []
        while True:
            try:
                data, addr = self.sock.recvfrom(65535)
                if data:
                    self.target = addr
                    out.append(data)
            except (BlockingIOError, InterruptedError):
                break
            except (ConnectionRefusedError, OSError):
                break
        return out

    def send_packet(self, data):
        if not data or self.target is None:
            return
        try:
            self.sock.sendto(data, self.target)
        except (BlockingIOError, InterruptedError, ConnectionRefusedError, OSError):
            pass

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


class _SerialUpstream:
    """Frame-aware MAVLink v1/v2 serial upstream with auto-reconnect for /dev/pixhawk-usb."""

    def __init__(self, device, baud, log):
        self.device = device
        self.baud = int(baud)
        self.log = log
        self._conn = None
        self._lock = threading.Lock()
        self._next_open = 0.0

    def _ensure_open(self):
        if self._conn is not None:
            return True
        now = time.monotonic()
        if now < self._next_open:
            return False
        self._next_open = now + 2.0
        try:
            from pymavlink import mavutil

            self._conn = mavutil.mavlink_connection(self.device, baud=self.baud, robust_parsing=True)
            self.log.info("serial upstream connected: %s @ %d", self.device, self.baud)
            return True
        except Exception as exc:
            self.log.warning("waiting for serial upstream %s: %s", self.device, type(exc).__name__)
            self._conn = None
            return False

    def fileno(self):
        if not self._ensure_open():
            return None
        port = getattr(self._conn, "port", None)
        if port is not None and hasattr(port, "fileno"):
            try:
                return port.fileno()
            except Exception:
                return None
        return None

    def recv_packets(self):
        if not self._ensure_open():
            return []
        packets = []
        try:
            port = self._conn.port
            avail = getattr(port, "in_waiting", 0) or 4096
            chunk = port.read(min(max(1, avail), 16384))
            if not chunk:
                return []
            msgs = self._conn.mav.parse_buffer(chunk)
            if msgs:
                for m in msgs:
                    buf = m.get_msgbuf()
                    if buf:
                        packets.append(bytes(buf))
        except Exception as exc:
            self.log.warning("serial read error (%s), reopening", type(exc).__name__)
            self.close()
        return packets

    def send_packet(self, data):
        if not data or not self._ensure_open():
            return
        with self._lock:
            try:
                self._conn.write(data)
            except Exception as exc:
                self.log.warning("serial write error (%s), reopening", type(exc).__name__)
                self.close()

    def close(self):
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:
                pass
            self._conn = None


class MavlinkHub:
    """Non-blocking local MAVLink packet hub between 1 upstream and N local UDP peers."""

    def __init__(self, upstream_spec, listen_addr, static_peers=None, upstream_bind=None, logger=None):
        self.log = logger or logging.getLogger("mavlink_hub")
        self.upstream_spec = upstream_spec
        self.upstream_bind = upstream_bind
        self.static_peers = [ parse_host_port(p) if isinstance(p, str) else tuple(p) for p in (static_peers or []) ]
        self.dynamic_peers = {}  # (host, port) -> last_seen_mono

        self.hub_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.hub_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        bind_host, bind_port = parse_host_port(listen_addr) if isinstance(listen_addr, str) else tuple(listen_addr)
        self.hub_sock.bind((bind_host, bind_port))
        self.hub_sock.setblocking(False)
        self.listen_addr = self.hub_sock.getsockname()

        if upstream_spec.startswith("serial:"):
            parts = upstream_spec.split(":")
            dev = parts[1]
            baud = int(parts[2]) if len(parts) >= 3 else 115200
            self.upstream = _SerialUpstream(dev, baud, self.log)
        elif upstream_spec.startswith("udp:"):
            target = parse_host_port(upstream_spec[4:])
            ubind = parse_host_port(upstream_bind) if isinstance(upstream_bind, str) and upstream_bind else upstream_bind
            self.upstream = _UdpUpstream(target, bind_addr=ubind)
        else:
            raise ValueError(f"Unsupported --upstream {upstream_spec!r} (expected udp:host:port or serial:/dev/...:baud)")

        self._stop = threading.Event()
        self._thread = None

    def start_background(self):
        self._thread = threading.Thread(target=self.serve_forever, daemon=True)
        self._thread.start()
        return self._thread

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        self.upstream.close()
        try:
            self.hub_sock.close()
        except OSError:
            pass

    def _fanout_to_peers(self, packet):
        now = time.monotonic()
        targets = set(self.static_peers)
        for peer, seen in list(self.dynamic_peers.items()):
            if now - seen > PEER_IDLE_TIMEOUT_S:
                self.dynamic_peers.pop(peer, None)
            else:
                targets.add(peer)
        for addr in targets:
            try:
                self.hub_sock.sendto(packet, addr)
            except (BlockingIOError, InterruptedError, ConnectionRefusedError, OSError):
                continue

    def _drain_hub_sock(self):
        now = time.monotonic()
        static_set = set(self.static_peers)
        while True:
            try:
                data, addr = self.hub_sock.recvfrom(65535)
            except (BlockingIOError, InterruptedError):
                break
            except (ConnectionRefusedError, OSError) as exc:
                if getattr(exc, "errno", None) in (errno.EBADF,):
                    return
                break
            if not data:
                continue
            if addr not in static_set and addr != self.listen_addr:
                self.dynamic_peers[addr] = now
            self.upstream.send_packet(data)

    def serve_forever(self):
        self.log.info(
            "mavlink_hub listening on %s:%d -> upstream %s (static peers: %s)",
            self.listen_addr[0],
            self.listen_addr[1],
            self.upstream_spec,
            ", ".join(f"{h}:{p}" for h, p in self.static_peers) or "none",
        )
        while not self._stop.is_set():
            rlist = [self.hub_sock]
            ufd = self.upstream.fileno()
            if ufd is not None and ufd >= 0:
                rlist.append(ufd)
            try:
                ready, _, _ = select.select(rlist, [], [], 0.2)
            except (InterruptedError, ValueError, OSError):
                if self._stop.is_set():
                    break
                time.sleep(0.05)
                continue

            if self.hub_sock in ready:
                self._drain_hub_sock()
            if ufd is not None and ufd in ready:
                for pkt in self.upstream.recv_packets():
                    self._fanout_to_peers(pkt)
            elif ufd is None:
                # Serial device not yet present; poll _ensure_open via fileno() next tick
                pass


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Local MAVLink UDP/Serial hub for DroneOS")
    ap.add_argument(
        "--upstream",
        required=True,
        help="PX4 upstream: udp:127.0.0.1:14580 or serial:/dev/pixhawk-usb:115200",
    )
    ap.add_argument(
        "--upstream-bind",
        default="",
        help="Optional local bind address for UDP upstream (e.g. 127.0.0.1:14540 in SITL)",
    )
    ap.add_argument(
        "--listen",
        default="127.0.0.1:14550",
        help="Local UDP hub listen address for client replies and ad-hoc udpout clients",
    )
    ap.add_argument(
        "--peer",
        action="append",
        default=[],
        help="Static local UDP peer (host:port) receiving PX4 stream (repeatable)",
    )
    raw = list(sys.argv[1:] if argv is None else argv)
    if "--ros-args" in raw:
        raw = raw[: raw.index("--ros-args")]
    return ap.parse_args(raw)


def main(argv=None):
    logging.basicConfig(level=logging.INFO, format="[%(asctime)s] %(name)s %(levelname)s: %(message)s")
    args = parse_args(argv)
    hub = MavlinkHub(
        upstream_spec=args.upstream,
        listen_addr=args.listen,
        static_peers=args.peer,
        upstream_bind=args.upstream_bind or None,
    )
    try:
        hub.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        hub.stop()


if __name__ == "__main__":
    main()
