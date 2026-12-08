#!/usr/bin/env python3
"""Detect-and-avoid SITL smoke check, run against a live fleet API.

  python3 fleet_api/daa_check.py hover  [--drone drone1]   traffic conflict while holding -> Return
  python3 fleet_api/daa_check.py patrol [--drone drone1]   traffic conflict in an onboard PATROL job -> drone_core abort -> Return, job ended
  python3 fleet_api/daa_check.py landing [--drone drone1]  person on the Home pad when landing there -> hold above the floor, alert, divert to a backup spot, land

Positions are metres from the drone's Home; the script never prints coordinates. Needs an admin token
(DRONEOS_API / DRONEOS_TOKEN or ~/.config/droneos/client.json). landing needs the drone's camera detector
running and a person placed on the pad (it waits for --placed-flag to exist).
"""

import argparse
import calendar
import json
import math
import os
import sys
import time

from droneos.client import Client, DroneError


def parse_utc(ts):
    s = str(ts).strip()
    if s.endswith("Z") and "." in s:
        body, frac = s[:-1].split(".", 1)
        if frac.isdigit():
            return float(calendar.timegm(time.strptime(body, "%Y-%m-%dT%H:%M:%S"))) + float("0." + frac)
    return float(calendar.timegm(time.strptime(s, "%Y-%m-%dT%H:%M:%SZ")))


def filter_log_since(entries, t):
    out = []
    for e in entries:
        try:
            if parse_utc(e["time"]) >= t - 1:
                out.append(e)
        except (KeyError, TypeError, ValueError):
            pass
    return out[::-1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", choices=["hover", "patrol", "landing"])
    ap.add_argument("--drone", default="drone1")
    ap.add_argument("--alt", type=float, default=30.0)
    ap.add_argument("--placed-flag", default="/tmp/daa_target_placed")
    a = ap.parse_args()
    c, d = Client(), a.drone
    t0 = time.time()

    def say(msg):
        print(f"+{time.time() - t0:6.1f}s {msg}", flush=True)

    def view():
        return c.request("GET", f"/api/v1/drones/{d}")

    def log_since(t):
        return filter_log_since(c.request("GET", f"/api/v1/log?limit=200&drone={d}"), t)

    def wait(pred, timeout, what):
        end, last = time.time() + timeout, None
        while time.time() < end:
            v = view()
            key = (v["mode"], v["armed"], v["landed_state"])
            if key != last:
                p = v["position"]
                say(f"{v['mode']} armed={v['armed']} {v['landed_state']} N{p['north'] or 0:.1f} E{p['east'] or 0:.1f} AGL{p['altitude'] or 0:.1f}")
                last = key
            if pred(v):
                return v
            time.sleep(0.5)
        raise SystemExit(f"FAIL: timeout waiting for {what}")

    def inject(north, heading, rel_alt=0.0, speed=60.0, callsign="DAACHK"):
        r = c.request("POST", "/api/v1/traffic/inject", {"drone": d, "north_m": north, "east_m": 0, "rel_alt_m": rel_alt,
                                                        "heading_deg": heading, "speed_mps": speed, "callsign": callsign})
        say(f"injected {r['icao']} {callsign}: {north:.0f} m north, heading {heading:.0f}, {speed:.0f} m/s, {rel_alt:+.0f} m")

    result = {"scenario": a.scenario, "drone": d, "ok": False}
    v = view()
    if not v["online"] or v["armed"]:
        raise SystemExit("FAIL: drone must be online and on the ground")
    t_start = time.time()
    try:
        if a.scenario in ("hover", "landing"):
            c.request("POST", f"/api/v1/drones/{d}/control", {"force": False})
            say("takeoff: " + c.request("POST", f"/api/v1/drones/{d}/takeoff", {"altitude": a.alt})["message"])
            wait(lambda v: (v["position"]["altitude"] or 0) >= a.alt - 1.5 and v["mode"] == "AUTO_LOITER", 90, "hover")
        if a.scenario == "hover":
            inject(4500, 180)
            v = wait(lambda v: v["mode"] == "AUTO_RTL", 120, "Return on traffic")
            ev = [e for e in log_since(t_start) if e.get("command") == "traffic_avoidance_triggered" and e.get("ok") is not False]
            who = ((ev[-1].get("args") or {}).get("by") or ev[-1].get("operator")) if ev else "PX4"
            say(f"{who} switched to AUTO_RTL on traffic")
            result["triggered_by"] = who
            wait(lambda v: not v["armed"], 180, "landing")
        elif a.scenario == "patrol":
            route = [[60, -40], [60, 40], [100, 40], [100, -40]]
            r = c.request("POST", f"/api/v1/drones/{d}/job", {"plugin": "patrol", "args": {"route": route, "altitude": a.alt, "loops": 3}})
            say(f"patrol job started: {r.get('job', r).get('id', '') if isinstance(r, dict) else r}")
            wait(lambda v: v["mode"] == "PATROL" and (v["position"]["altitude"] or 0) > a.alt - 3, 150, "PATROL")
            time.sleep(5)
            inject(4500, 180)
            v = wait(lambda v: v["mode"] == "AUTO_RTL", 120, "abort to Return")
            ev = [e for e in log_since(t_start) if e["command"] == "traffic_avoidance_triggered" and e.get("ok") is not False]
            say(f"traffic_avoidance_triggered events: {len(ev)} {json.dumps(ev[0]['args']) if ev else ''}")
            result["avoidance_events"] = len(ev)
            wait(lambda v: not v["armed"], 240, "landing")
            jend = [e for e in log_since(t_start) if e["command"] == "job_end"]
            say(f"job_end: {jend[-1]['message'] if jend else 'NONE'}")
            result["job_end"] = jend[-1]["message"] if jend else None
        elif a.scenario == "landing":
            c.request("POST", f"/api/v1/drones/{d}/goto", {"north": 0, "east": 0, "altitude": a.alt})
            wait(lambda v: math.hypot(v["position"]["north"] or 0, v["position"]["east"] or 0) < 1.5, 120, "over the Home pad")
            say(f"waiting for the person on the Home pad ({a.placed_flag})")
            end = time.time() + 300
            while not os.path.exists(a.placed_flag) and time.time() < end:
                time.sleep(1)
            time.sleep(4)   # let the camera confirm the track (3 frames)
            say("land: " + c.request("POST", f"/api/v1/drones/{d}/land", {})["message"])
            wait(lambda v: any(e["command"] == "landing_zone_occupied" for e in log_since(t_start)), 120, "landing_zone_occupied")
            lz = [e for e in log_since(t_start) if e["command"] == "landing_zone_occupied"]
            say(f"landing_zone_occupied: {lz[0]['message']}")
            result["landing_zone_occupied"] = lz[0]["message"]
            v = wait(lambda v: not v["armed"], 240, "landing at the backup spot")
            p = v["position"]
            result["landed_from_home_m"] = round(math.hypot(p["north"] or 0, p["east"] or 0), 1)
            say(f"landed {result['landed_from_home_m']} m from Home")
    finally:
        try:
            c.request("DELETE", "/api/v1/traffic/inject")
        except DroneError:
            pass
        try:
            c.request("DELETE", f"/api/v1/drones/{d}/control")
        except DroneError:
            pass
    time.sleep(10)
    fl = c.request("GET", f"/api/v1/flights?drone={d}&limit=5")
    fl = fl if isinstance(fl, list) else fl.get("flights", [])
    rep = c.request("GET", f"/api/v1/flights/{fl[0]['id']}")
    daa = rep.get("daa") or {}
    result.update(flight=rep["id"], verdict=rep["verdict"], ulog_sha256=(rep.get("recording") or {}).get("px4_ulog_sha256"),
                  daa={k: daa.get(k) for k in ("caution_alerts", "warning_alerts", "avoidance_triggered", "landing_zone_occupied", "closest_range_m")},
                  findings=[(f.get("code"), f["severity"], f["title"]) for f in rep.get("findings", []) if f.get("code")])
    checks = {"hover": daa.get("warning_alerts", 0) >= 1,
              "patrol": result.get("avoidance_events", 0) >= 1 and "traffic" in (result.get("job_end") or ""),
              "landing": result.get("landed_from_home_m", 0) > 10 and daa.get("landing_zone_occupied", 0) >= 1}
    result["ok"] = checks[a.scenario]
    print("RESULT " + json.dumps(result), flush=True)
    sys.exit(0 if result["ok"] else 1)


if __name__ == "__main__":
    main()
