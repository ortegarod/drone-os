#!/usr/bin/env python3
"""Detect-and-avoid SITL verification script, run against a live fleet API.

Scenarios:
  python3 fleet_api/daa_check.py hover             [--drone drone1 --alt 30]
  python3 fleet_api/daa_check.py patrol            [--drone drone1 --alt 30]
  python3 fleet_api/daa_check.py receding          [--drone drone1 --alt 30]
  python3 fleet_api/daa_check.py above             [--drone drone1 --alt 30]
  python3 fleet_api/daa_check.py below             [--drone drone1 --alt 40]
  python3 fleet_api/daa_check.py airliner          [--drone drone1 --alt 30]
  python3 fleet_api/daa_check.py ground            [--drone drone1]
  python3 fleet_api/daa_check.py surveillance_lost [--drone drone1 --alt 30 --stop-cmd '...']
  python3 fleet_api/daa_check.py landing           [--drone drone1]

Positions are metres from the drone's Home; the script never prints coordinates. Needs an admin token
(DRONEOS_API / DRONEOS_TOKEN or ~/.config/droneos/client.json). landing needs the drone's camera detector
running and a person placed on the pad (it waits for --placed-flag to exist).
"""

import argparse
import calendar
import json
import math
import os
import subprocess
import sys
import time

from droneos.client import Client, DroneError

SCENARIOS = (
    "hover",
    "patrol",
    "receding",
    "above",
    "below",
    "airliner",
    "ground",
    "surveillance_lost",
    "landing",
)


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
    ap.add_argument("scenario", choices=SCENARIOS)
    ap.add_argument("--drone", default="drone1")
    ap.add_argument("--alt", type=float, default=30.0)
    ap.add_argument("--observe-s", type=float, default=None)
    ap.add_argument("--stop-cmd", default="")
    ap.add_argument("--start-cmd", default="")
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

    peak_alt = [0.0]

    def sample_view():
        v = view()
        alt = (v.get("position") or {}).get("altitude")
        if isinstance(alt, (int, float)) and alt > peak_alt[0]:
            peak_alt[0] = float(alt)
        return v

    def wait(pred, timeout, what):
        end, last = time.time() + timeout, None
        while time.time() < end:
            v = sample_view()
            key = (v["mode"], v["armed"], v["landed_state"])
            if key != last:
                p = v["position"]
                say(f"{v['mode']} armed={v['armed']} {v['landed_state']} N{p['north'] or 0:.1f} E{p['east'] or 0:.1f} H{p['altitude'] or 0:.1f} above Home")
                last = key
            if pred(v):
                return v
            time.sleep(0.5)
        raise SystemExit(f"FAIL: timeout waiting for {what}")

    def inject(north, course, rel_alt=0.0, speed=60.0, callsign="DAACHK"):
        r = c.request(
            "POST",
            "/api/v1/traffic/inject",
            {
                "drone": d,
                "north_m": north,
                "east_m": 0,
                "rel_alt_m": rel_alt,
                "course_deg": course,
                "heading_deg": course,
                "speed_mps": speed,
                "callsign": callsign,
            },
        )
        say(f"injected {r['icao']} {callsign}: {north:.0f} m north, course {course:.0f}, {speed:.0f} m/s, {rel_alt:+.0f} m")
        return r

    result = {"scenario": a.scenario, "drone": d, "ok": False}
    v = view()
    if not v["online"] or v["armed"]:
        raise SystemExit("FAIL: drone must be online and on the ground")
    t_start = time.time()
    skip_flight_report = False

    try:
        if a.scenario in ("hover", "receding", "above", "below", "airliner", "landing"):
            hover_alt = max(a.alt, 40.0) if a.scenario == "below" else a.alt
            c.request("POST", f"/api/v1/drones/{d}/control", {"force": False})
            say("takeoff: " + c.request("POST", f"/api/v1/drones/{d}/takeoff", {"altitude": hover_alt})["message"])
            wait(lambda v: (v["position"]["altitude"] or 0) >= hover_alt - 1.5 and v["mode"] == "AUTO_LOITER", 90, "hover")
            peak_alt[0] = float((view().get("position") or {}).get("altitude") or hover_alt)

        if a.scenario == "hover":
            inject(4500, 180, rel_alt=0.0, speed=60.0)
            wait(
                lambda v: v["mode"] == "AUTO_RTL"
                or any(e.get("command") == "traffic_avoidance_triggered" and e.get("ok") is not False for e in log_since(t_start)),
                120,
                "onboard traffic avoidance",
            )
            ev = [e for e in log_since(t_start) if e.get("command") == "traffic_avoidance_triggered" and e.get("ok") is not False]
            who = ((ev[-1].get("args") or {}).get("by") or ev[-1].get("operator")) if ev else "drone_core"
            act = (ev[-1].get("args") or {}).get("action") if ev else "DESCEND_HOLD"
            say(f"{who} triggered {act} on traffic")
            result["triggered_by"] = who
            result["action"] = act
            wait(lambda v: v["mode"] == "AUTO_RTL" or not v["armed"], 150, "recovery RTL after clear")
            result["max_alt_m"] = round(peak_alt[0], 2)
            wait(lambda v: not v["armed"], 180, "landing")

        elif a.scenario == "patrol":
            route = [[60, -40], [60, 40], [100, 40], [100, -40]]
            r = c.request("POST", f"/api/v1/drones/{d}/job", {"plugin": "patrol", "args": {"route": route, "altitude": a.alt, "loops": 3}})
            say(f"patrol job started: {r.get('job', r).get('id', '') if isinstance(r, dict) else r}")
            wait(lambda v: v["mode"] == "PATROL" and (v["position"]["altitude"] or 0) > a.alt - 3, 150, "PATROL")
            time.sleep(5)
            inject(4500, 180, rel_alt=0.0, speed=60.0)
            wait(
                lambda v: v["mode"] == "AUTO_RTL"
                or any(e.get("command") == "traffic_avoidance_triggered" and e.get("ok") is not False for e in log_since(t_start)),
                120,
                "onboard traffic avoidance",
            )
            ev = [e for e in log_since(t_start) if e["command"] == "traffic_avoidance_triggered" and e.get("ok") is not False]
            say(f"traffic_avoidance_triggered events: {len(ev)} {json.dumps(ev[0]['args']) if ev else ''}")
            result["avoidance_events"] = len(ev)
            result["action"] = (ev[0].get("args") or {}).get("action") if ev else None
            wait(lambda v: not v["armed"], 240, "landing")
            jend = [e for e in log_since(t_start) if e["command"] == "job_end"]
            say(f"job_end: {jend[-1]['message'] if jend else 'NONE'}")
            result["job_end"] = jend[-1]["message"] if jend else None

        elif a.scenario in ("receding", "airliner"):
            obs = a.observe_s if a.observe_s is not None else (60.0 if a.scenario == "receding" else 45.0)
            if a.scenario == "receding":
                inject(800, 0, rel_alt=0.0, speed=40.0)
            else:
                inject(2200, 180, rel_alt=400.0, speed=70.0)
            end_obs = time.time() + obs
            mode_changed = False
            while time.time() < end_obs:
                cur = sample_view()
                if cur["mode"] != "AUTO_LOITER":
                    mode_changed = True
                    break
                time.sleep(1.0)
            evs = log_since(t_start)
            bad_alerts = [
                e for e in evs
                if e.get("command") in ("traffic_alert", "traffic_avoidance_triggered")
                and (e.get("command") == "traffic_avoidance_triggered" or (e.get("args") or {}).get("tier") in ("caution", "warning"))
            ]
            result["mode_unchanged"] = not mode_changed
            result["spurious_alerts"] = len(bad_alerts)
            c.request("DELETE", "/api/v1/traffic/inject")
            c.request("POST", f"/api/v1/drones/{d}/land", {})
            wait(lambda v: not v["armed"], 180, "landing")

        elif a.scenario == "above":
            inject(1500, 180, rel_alt=60.0, speed=60.0)
            wait(
                lambda v: any(e.get("command") == "traffic_avoidance_triggered" and e.get("ok") is not False for e in log_since(t_start)),
                45,
                "DESCEND_HOLD on aircraft above",
            )
            ev = [e for e in log_since(t_start) if e.get("command") == "traffic_avoidance_triggered" and e.get("ok") is not False][-1]
            result["action"] = (ev.get("args") or {}).get("action")
            result["alt_datum"] = (ev.get("args") or {}).get("alt_datum")
            wait(lambda v: v["mode"] == "AUTO_RTL", 120, "recovery RTL after clear")
            wait(lambda v: not v["armed"], 180, "landing")

        elif a.scenario == "below":
            hover_alt = max(a.alt, 40.0)
            inject(1500, 180, rel_alt=-30.0, speed=60.0)
            wait(
                lambda v: any(e.get("command") == "traffic_avoidance_triggered" and e.get("ok") is not False for e in log_since(t_start)),
                45,
                "HOLD on aircraft below",
            )
            ev = [e for e in log_since(t_start) if e.get("command") == "traffic_avoidance_triggered" and e.get("ok") is not False][-1]
            result["action"] = (ev.get("args") or {}).get("action")
            min_hold_alt = hover_alt
            end_hold = time.time() + 15.0
            while time.time() < end_hold:
                cur = sample_view()
                if cur["mode"] == "AUTO_RTL":
                    break
                cur_h = (cur.get("position") or {}).get("altitude")
                if isinstance(cur_h, (int, float)) and cur_h < min_hold_alt:
                    min_hold_alt = float(cur_h)
                time.sleep(0.5)
            result["min_hold_alt_m"] = round(min_hold_alt, 2)
            result["held_altitude"] = abs(min_hold_alt - hover_alt) <= 1.5
            wait(lambda v: v["mode"] == "AUTO_RTL", 120, "recovery RTL after clear")
            wait(lambda v: not v["armed"], 180, "landing")

        elif a.scenario == "ground":
            skip_flight_report = True
            obs = a.observe_s if a.observe_s is not None else 10.0
            init_mode = v["mode"]
            inject(800, 180, rel_alt=0.0, speed=60.0)
            time.sleep(obs)
            v_after = view()
            evs = log_since(t_start)
            trig = [e for e in evs if e.get("command") == "traffic_avoidance_triggered"]
            c.request("DELETE", "/api/v1/traffic/inject")
            c.request("POST", f"/api/v1/drones/{d}/control", {"force": False})
            c.request("POST", f"/api/v1/drones/{d}/arm", {})
            v_armed = wait(lambda x: x["armed"], 15, "arm after ground traffic")
            c.request("POST", f"/api/v1/drones/{d}/disarm", {})
            wait(lambda x: not x["armed"], 15, "disarm")
            result["stayed_disarmed"] = not v_after["armed"]
            result["mode_unchanged"] = v_after["mode"] == init_mode
            result["avoidance_triggered"] = len(trig)
            result["armed_afterwards"] = bool(v_armed["armed"])
            result["ok"] = (
                result["stayed_disarmed"]
                and result["mode_unchanged"]
                and result["avoidance_triggered"] == 0
                and result["armed_afterwards"]
            )

        elif a.scenario == "surveillance_lost":
            c.request("POST", "/api/v1/bvlos", {"enabled": True})
            route = [[60, -40], [60, 40], [100, 40], [100, -40]]
            c.request("POST", f"/api/v1/drones/{d}/job", {"plugin": "patrol", "args": {"route": route, "altitude": a.alt, "loops": 3}})
            wait(lambda v: v["mode"] == "PATROL" and (v["position"]["altitude"] or 0) > a.alt - 3, 150, "PATROL")
            t_cut = time.time()
            if a.stop_cmd:
                subprocess.run(a.stop_cmd, shell=True, check=True)
            wait(
                lambda _: any(e.get("command") == "traffic_avoidance_alert" for e in log_since(t_cut)),
                5.0,
                "surveillance-lost ALERT_ONLY within 2 s",
            )
            result["alert_delay_s"] = round(time.time() - t_cut, 2)
            wait(lambda v: v["mode"] == "AUTO_RTL", 20.0, "BVLOS surveillance-lost RTL after 10 s")
            result["rtl_delay_s"] = round(time.time() - t_cut, 2)
            if a.start_cmd:
                subprocess.run(a.start_cmd, shell=True, check=False)
            wait(lambda v: not v["armed"], 240, "landing")
            jend = [e for e in log_since(t_start) if e.get("command") == "job_end"]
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
        if a.scenario == "surveillance_lost" and a.start_cmd:
            subprocess.run(a.start_cmd, shell=True, check=False)
        try:
            c.request("DELETE", "/api/v1/traffic/inject")
        except DroneError:
            pass
        try:
            c.request("DELETE", f"/api/v1/drones/{d}/control")
        except DroneError:
            pass

    if not skip_flight_report:
        time.sleep(10)
        fl = c.request("GET", f"/api/v1/flights?drone={d}&limit=5")
        fl = fl if isinstance(fl, list) else fl.get("flights", [])
        rep = c.request("GET", f"/api/v1/flights/{fl[0]['id']}")
        daa = rep.get("daa") or {}
        result.update(
            flight=rep["id"],
            verdict=rep["verdict"],
            ulog_sha256=(rep.get("recording") or {}).get("px4_ulog_sha256"),
            daa={k: daa.get(k) for k in ("caution_alerts", "warning_alerts", "avoidance_triggered", "landing_zone_occupied", "closest_range_m", "max_response_delay_s")},
            findings=[(f.get("code"), f["severity"], f["title"]) for f in rep.get("findings", []) if f.get("code")],
        )
        checks = {
            "hover": daa.get("warning_alerts", 0) >= 1 and daa.get("avoidance_triggered", 0) >= 1 and result.get("triggered_by") != "fleet_api",
            "patrol": result.get("avoidance_events", 0) >= 1 and "traffic" in (result.get("job_end") or ""),
            "receding": bool(result.get("mode_unchanged")) and result.get("spurious_alerts", 1) == 0,
            "above": result.get("action") == "DESCEND_HOLD" and result.get("alt_datum") == "pressure",
            "below": result.get("action") == "HOLD" and bool(result.get("held_altitude")),
            "airliner": bool(result.get("mode_unchanged")) and result.get("spurious_alerts", 1) == 0,
            "surveillance_lost": (
                result.get("alert_delay_s", 99.0) <= 3.0
                and 7.5 <= result.get("rtl_delay_s", 0.0) <= 14.0
                and bool(result.get("job_end"))
            ),
            "landing": result.get("landed_from_home_m", 0) > 10 and daa.get("landing_zone_occupied", 0) >= 1,
        }
        result["ok"] = checks[a.scenario]

    print("RESULT " + json.dumps(result), flush=True)
    sys.exit(0 if result["ok"] else 1)


if __name__ == "__main__":
    main()
