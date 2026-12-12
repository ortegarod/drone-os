#!/usr/bin/env python3
"""Local MAVLink UDP/Serial multiplexer for DroneOS companion services.

Binds a single upstream PX4 MAVLink transport — either serial (the TELEM1 UART,
/dev/px4-mavlink on the companion, RTS/CTS on) or SITL onboard UDP
(127.0.0.1:14540+i <-> 127.0.0.1:14580+i per
PX4 ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink:4-5, 28) — and fans MAVLink
datagrams out to dedicated localhost UDP ports so geofence_loader, flight_spooler,
PX4 parameter tools, and ADSB_VEHICLE traffic_bridge never contend for one socket
or serial file descriptor.
"""

import argparse
import errno
import logging
import select
import signal
import socket
import sys
import threading
import time

PEER_IDLE_TIMEOUT_S = 120.0
# Link health: log the autopilot HEARTBEAT age every HEALTH_LOG_PERIOD_S, warn above
# HEARTBEAT_STALE_S (PX4 sends HEARTBEAT at 1 Hz on every MAVLink instance).
HEALTH_LOG_PERIOD_S = 10.0
HEARTBEAT_STALE_S = 3.0


def parse_upstream_spec(spec):
    """'udp:host:port' or 'serial:/dev/x[:baud[:rtscts]]' -> dict. Raises ValueError otherwise."""
    if spec.startswith("serial:"):
        parts = spec.split(":")
        if len(parts) > 4 or not parts[1]:
            raise ValueError(f"bad serial upstream {spec!r} (expected serial:/dev/...:baud[:rtscts])")
        baud = int(parts[2]) if len(parts) >= 3 and parts[2] else 115200
        flow = parts[3] if len(parts) == 4 else ""
        if flow not in ("", "rtscts"):
            raise ValueError(f"bad serial flow control {flow!r} in {spec!r} (only 'rtscts' is supported)")
        return {"kind": "serial", "device": parts[1], "baud": baud, "rtscts": flow == "rtscts"}
    if spec.startswith("udp:"):
        return {"kind": "udp", "target": parse_host_port(spec[4:])}
    raise ValueError(f"Unsupported --upstream {spec!r} (expected udp:host:port or serial:/dev/...:baud[:rtscts])")


def parse_host_port(spec):
    host, port_s = spec.rsplit(":", 1)
    return (host.strip() or "127.0.0.1", int(port_s))


def _resolve_ipv4_addr(addr):
    if addr is None:
        return None
    host, port = addr
    try:
        resolved = socket.gethostbyname(host)
    except OSError:
        resolved = host
    return (resolved, int(port))


def _crc16_mcrf4xx(buf):
    crc = 0xFFFF
    for b in buf:
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def _is_autopilot_heartbeat(data):
    """True when `data` begins with a valid MAVLink v1/v2 HEARTBEAT from an autopilot component."""
    if not data or len(data) < 17:
        return False
    stx = data[0]
    if stx == 0xFE:  # MAVLink v1: FE len seq sys comp msgid payload[9] crc[2]
        plen = data[1]
        if plen != 9 or len(data) < 8 + plen:
            return False
        comp_id, msg_id = data[4], data[5]
        if msg_id != 0:
            return False
        raw = bytes(data[1 : 6 + plen]) + b"\x32"  # HEARTBEAT CRC_EXTRA = 50 (0x32)
        want = _crc16_mcrf4xx(raw)
        got = data[6 + plen] | (data[7 + plen] << 8)
        if want != got:
            return False
        autopilot = data[6 + 5]  # payload byte 5 = autopilot
        return comp_id == 1 and autopilot != 8
    if stx == 0xFD:  # MAVLink v2: FD len incompat compat seq sys comp msgid[3] payload[<=9] crc[2]
        plen = data[1]
        if plen > 9 or len(data) < 12 + plen:
            return False
        comp_id = data[6]
        msg_id = data[7] | (data[8] << 8) | (data[9] << 16)
        if msg_id != 0:
            return False
        raw = bytes(data[1 : 10 + plen]) + b"\x32"
        want = _crc16_mcrf4xx(raw)
        got = data[10 + plen] | (data[11 + plen] << 8)
        if want != got:
            return False
        payload = bytes(data[10 : 10 + plen]).ljust(9, b"\x00")
        autopilot = payload[5]
        return comp_id == 1 and autopilot != 8
    return False


class _UdpUpstream:
    def __init__(self, target_addr, bind_addr=None, logger=None):
        self.log = logger or logging.getLogger("mavlink_hub")
        resolved = _resolve_ipv4_addr(target_addr)
        if resolved is not None and resolved[1] > 0:
            self.target = resolved
            self._locked = True
        else:
            self.target = None
            self._locked = False
        self._expected_host = resolved[0] if resolved is not None else None
        self._warned_unexpected = False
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
                if not data:
                    continue
                if self._locked:
                    if addr != self.target:
                        if not self._warned_unexpected:
                            self._warned_unexpected = True
                            self.log.warning(
                                "ignoring UDP datagram on upstream socket from %s:%d (locked to %s:%d)",
                                addr[0],
                                addr[1],
                                self.target[0],
                                self.target[1],
                            )
                        continue
                    out.append(data)
                else:
                    host_ok = self._expected_host in (None, "", "0.0.0.0", addr[0])
                    if host_ok and _is_autopilot_heartbeat(data):
                        self.target = addr
                        self._locked = True
                        self.log.info("locked UDP upstream target to autopilot %s:%d", addr[0], addr[1])
                        out.append(data)
                    elif not self._warned_unexpected:
                        self._warned_unexpected = True
                        self.log.warning(
                            "ignoring non-autopilot UDP datagram on unlocked upstream socket from %s:%d",
                            addr[0],
                            addr[1],
                        )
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
    """Frame-aware MAVLink v1/v2 serial upstream with auto-reconnect (TELEM UART adapter)."""

    def __init__(self, device, baud, log, rtscts=False):
        self.device = device
        self.baud = int(baud)
        self.rtscts = bool(rtscts)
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
            if self.rtscts:
                # PX4 TELEM1/TELEM2 have RTS/CTS; without it a log-download burst overruns the UART
                self._conn.set_rtscts(True)
            self.log.info(
                "serial upstream connected: %s @ %d%s", self.device, self.baud, " (RTS/CTS)" if self.rtscts else ""
            )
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

        up = parse_upstream_spec(upstream_spec)
        if up["kind"] == "serial":
            self.upstream = _SerialUpstream(up["device"], up["baud"], self.log, rtscts=up["rtscts"])
        else:
            ubind = parse_host_port(upstream_bind) if isinstance(upstream_bind, str) and upstream_bind else upstream_bind
            self.upstream = _UdpUpstream(up["target"], bind_addr=ubind, logger=self.log)

        now = time.monotonic()
        self._started = now
        self._last_heartbeat = None
        self._heartbeat_stale = False
        self._next_health_log = now + HEALTH_LOG_PERIOD_S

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

    def _note_upstream_packet(self, packet, now):
        if not _is_autopilot_heartbeat(packet):
            return
        if self._heartbeat_stale:
            gap = now - (self._last_heartbeat if self._last_heartbeat is not None else self._started)
            self.log.info("PX4 HEARTBEAT back on upstream %s after %.1f s", self.upstream_spec, gap)
            self._heartbeat_stale = False
        self._last_heartbeat = now

    def _health_tick(self, now):
        """Log the PX4 HEARTBEAT age every HEALTH_LOG_PERIOD_S; warn as soon as it passes HEARTBEAT_STALE_S."""
        ref = self._last_heartbeat if self._last_heartbeat is not None else self._started
        age = now - ref
        seen = "" if self._last_heartbeat is not None else " (none seen since start)"
        if age > HEARTBEAT_STALE_S and not self._heartbeat_stale:
            self._heartbeat_stale = True
            self.log.warning("no PX4 HEARTBEAT on upstream %s for %.1f s%s", self.upstream_spec, age, seen)
        if now >= self._next_health_log:
            self._next_health_log = now + HEALTH_LOG_PERIOD_S
            if self._heartbeat_stale:
                self.log.warning("PX4 link down: HEARTBEAT age %.1f s on upstream %s%s", age, self.upstream_spec, seen)
            else:
                self.log.info("PX4 link ok: HEARTBEAT age %.1f s", age)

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
                now = time.monotonic()
                for pkt in self.upstream.recv_packets():
                    self._note_upstream_packet(pkt, now)
                    self._fanout_to_peers(pkt)
            # ufd None: serial device not yet present; fileno() retries _ensure_open next tick
            self._health_tick(time.monotonic())


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Local MAVLink UDP/Serial hub for DroneOS")
    ap.add_argument(
        "--upstream",
        required=True,
        help="PX4 upstream: udp:127.0.0.1:14580 or serial:/dev/px4-mavlink:921600:rtscts",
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
    # docker stop / systemctl stop: leave the loop (within its 0.2 s select) and exit 0, not 143 (killed by SIGTERM)
    signal.signal(signal.SIGTERM, lambda *_: hub._stop.set())
    try:
        hub.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        hub.stop()


if __name__ == "__main__":
    main()
