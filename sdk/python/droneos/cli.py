"""droneos: command-line control of DroneOS drones (operators and the AI agent use this).

  droneos drones                         fleet overview
  droneos status drone1 [--json]         one drone
  droneos takeoff drone1 [--alt 10]      arm and climb, waits until there
  droneos goto drone1 N E [--alt A] [--heading DEG] [--speed S]   PX4 flies there and holds
  droneos hold drone1                    stop and hover (ends go-to / orbit / patrol)
  droneos orbit drone1 N E [--radius 20] [--speed 3] [--alt A] [--ccw]   circle a point, nose in
  droneos land drone1 | home drone1      waits until disarmed
  droneos patrol drone1 "40,0 40,30 -10,30" [--alt 30] [--loops 2] [--speed 5]   onboard; waits until landed
  droneos patrol drone1 map [...]        fly the drone's shared route (the points on the map)
  droneos dispatch drone1 INCIDENT [--alt 50]   Dispatch job: fly to the incident (climbs first)
  droneos start drone1 PLUGIN [key=value ...]   start any plugin's job, e.g. start drone1 inspect north=20 east=30
  droneos plugins                        installed plugins (job types)
  droneos plugins install MANIFEST.json  install/update a plugin live; prints its token once
  droneos plugins remove ID              remove an installed plugin
  droneos me                             who you are (operator name, role)
  droneos operators                      everyone with access (admins)
  droneos operators add NAME [--role R]  new account (admin|pilot|viewer); prints its token once
  droneos operators role NAME R | token NAME | remove NAME
  droneos job drone1                     the drone's current job (patrol, dispatch, ...)
  droneos jobs [--drone drone1] [-n 10]  finished jobs and how they ended
  droneos flights [--drone drone1] [-n 20] [--json]   post-flight FAA reports
  droneos flights ID [--json|--csv|--raw] [-o FILE]   inspect or export one flight log
  droneos flights bundle ID [ID ...] [-o DIR]   FAA waiver evidence bundle(s) (.zip with SHA256SUMS)
  droneos route drone1 ["40,0 40,30 -10,30" | clear]   show or set the shared route (operator drags it on the map)
  droneos arm|disarm drone1
  droneos kill drone1 --yes              EMERGENCY motor cut
  droneos control drone1 take [--force] | release
  droneos log [--drone drone1] [-n 20]
  droneos geofence [status] [--json]      the property fence + per-drone "Onboard PX4 synced"
  droneos geofence set-rally "R1=LAT,LON[,ALT] LAT,LON ..." | clear   backup safe landing spots (PX4 rally points)
  droneos geofence set-floor 25 [--rtl 30]   min safe cruise altitude above the trees (+ return-home altitude)
  droneos geofence sync                  push the fence to the drones again and reload it into PX4
  droneos preflight drone1 [--json]       the 8 BVLOS pre-flight checks (READY / BLOCKED and why)
  droneos bvlos [status|on|off|freeze|unfreeze]   BVLOS Mode: refuse takeoff/job start unless all checks pass
  droneos bvlos attest drone1 MODULE SERIAL       record a standalone Remote ID broadcast module

Add --no-wait to return as soon as the command is accepted.
Config: DRONEOS_API / DRONEOS_TOKEN, or ~/.config/droneos/client.json {"api": ..., "token": ...}
"""

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

from .client import Client, DroneError
from .drone import (Drone, attest_remote_id, bvlos, fleet, flight, flight_bundle, flights, freeze_bvlos, geofence,
                    geofence_synced, preflight, set_bvlos, set_cruise_floor, set_rally_points, sync_geofence,
                    unfreeze_bvlos, wait_geofence_synced)


def _preflight_text(r):
    lines = [f"{r['drone']}: {'READY' if r['ready'] else 'BLOCKED'}  (BVLOS Mode {'ON' if r.get('bvlos_mode') else 'off'}, "
             f"release {r['manifest']['release']}, manifest {r['manifest']['hash']})"]
    for c in r["checks"]:
        lines.append(f"  [{'ok' if c['ok'] else 'FAIL'}] {c['id']:<10} {c['detail']}")
    return "\n".join(lines)


def _row(d):
    p, b = d["position"], d["battery"]
    status = "OFFLINE" if not d["online"] else ("ARMED" if d["armed"] else "landed")
    ctl = d["controller"] or "-"
    f = lambda v, w, n=1: f"{v:>{w}.{n}f}" if isinstance(v, (int, float)) else f"{'-':>{w}}"
    fs = "  FAILSAFE: " + ", ".join(d.get("failsafe_reasons") or []) if d.get("failsafe") else ""
    return (f"{d['name']:<8} {status:<8} {str(d['mode']):<12} N{f(p['north'], 7)} E{f(p['east'], 7)} "
            f"alt {f(p['altitude'], 5)} m  bat {f(b['percent'], 3, 0)}%  control {ctl}{fs}")


def _flight_row(r):
    v = r.get("version") or {}
    rec = r.get("recording") or {}
    sha = (v.get("git_sha") or "-")[:8]
    fs = " [FAILSAFE]" if (r.get("failsafes") or {}).get("triggered") else ""
    bf = " [BACKFILLED]" if (rec.get("onboard_backfilled") or v.get("onboard_backfilled")) else ""
    return (f"{r['id']:<24} {r['drone']:<8} {r.get('duration_s', 0):>6.1f}s  "
            f"{r.get('verdict', '?'):<8} sha:{sha:<8} {r.get('headline', '')}{fs}{bf}")


def _short_digest(d):
    if not d:
        return "-"
    return f"sha256:{d[7:19]}" if str(d).startswith("sha256:") else str(d)[:16]


def _flight_detail(r):
    v = r.get("version") or {}
    rec = r.get("recording") or {}
    dig = v.get("container_digests") or {}
    api_img = v.get("fleet_api_image_digest") or dig.get("fleet_api")
    dc_img = v.get("drone_core_image_digest") or dig.get("drone_core")
    dc_ver = v.get("drone_core_git_sha") or v.get("drone_core_build") or "-"
    psrc = v.get("px4_params_source") or "-"
    backfilled = bool(rec.get("onboard_backfilled") or v.get("onboard_backfilled"))
    bf_n = int(rec.get("backfilled_samples") if rec.get("backfilled_samples") is not None else (v.get("backfilled_samples") or 0))
    ulog_sha = rec.get("px4_ulog_sha256") or v.get("px4_ulog_sha256")
    ulog_file = rec.get("px4_ulog_file") or v.get("px4_ulog_file")
    ulog_status = rec.get("px4_ulog_status") or v.get("px4_ulog_status")
    ulog_bytes = rec.get("px4_ulog_bytes")
    log_id = rec.get("px4_log_id") if rec.get("px4_log_id") is not None else v.get("px4_log_id")
    log_mtime = rec.get("px4_log_mtime_utc") or v.get("px4_log_mtime_utc")
    bf_label = f"[ONBOARD BACKFILLED +{bf_n} samples]" if backfilled else "cloud_live"
    if ulog_sha and ulog_status != "pending":
        ulog_label = f"{ulog_sha}" + (f" ({ulog_file})" if ulog_file else "")
    elif ulog_status == "pending":
        ulog_label = "pending" + (f" ({ulog_bytes} B)" if ulog_bytes else "")
    else:
        ulog_label = "-"
    ulog_extra = []
    if ulog_status:
        ulog_extra.append(f"px4_ulog_status={ulog_status}")
    if log_id is not None:
        ulog_extra.append(f"px4_log_id={log_id}")
    if log_mtime:
        ulog_extra.append(f"px4_log_mtime_utc={log_mtime} (last-modified)")
    onboard_line = f"  onboard:  {bf_label}  px4_ulog_sha256={ulog_label}" + (
        "  " + "  ".join(ulog_extra) if ulog_extra else ""
    )
    alt = r.get("altitude") or {}
    fs = r.get("failsafes") or {}
    lines = [
        f"Flight {r['id']}  ({r['drone']}, pilot {r.get('operator', '?')}, {r.get('verdict', '?')})",
        f"  window:   {r.get('start_iso', '?')} -> {r.get('end_iso', '?')}  "
        f"armed {r.get('duration_s', 0)}s  airborne {r.get('airborne_s', 0)}s  samples {r.get('samples_count', 0)}",
        f"  version:  git_sha={v.get('git_sha') or '-'}  drone_core={dc_ver}  "
        f"px4_params_sha256={v.get('px4_params_sha256') or '-'} ({psrc})  "
        f"fence_hash={v.get('geofence_onboard_hash') or '-'}",
        f"  images:   fleet_api={_short_digest(api_img)}  drone_core={_short_digest(dc_img)}",
        onboard_line,
        f"  altitude: cmd {alt.get('commanded_agl_m') if alt.get('commanded_agl_m') is not None else '-'}m -> "
        f"peak {alt.get('effective_peak_agl_m') if alt.get('effective_peak_agl_m') is not None else '-'}m above Home  "
        f"AMSL {alt.get('start_amsl_m') if alt.get('start_amsl_m') is not None else '-'}m -> "
        f"{alt.get('end_amsl_m') if alt.get('end_amsl_m') is not None else '-'}m "
        f"(drift {alt.get('amsl_drift_m') if alt.get('amsl_drift_m') is not None else '-'}m)",
        f"  failsafe: {', '.join(fs.get('reasons') or []) if fs.get('triggered') else 'none'}",
    ]
    for f in r.get("findings") or []:
        lines.append(f"  [{f.get('severity')}] {f.get('subsystem')}: {f.get('title')}")
    return "\n".join(lines)


def _points(text):
    try:
        route = [tuple(float(v) for v in pt.split(",")) for pt in text.split()]
        if not route or not all(len(p) == 2 and all(math.isfinite(x) for x in p) for p in route):
            raise ValueError("bad route")
        return route
    except ValueError:
        sys.exit('route must look like "40,0 40,30 -10,30" (north,east in meters)')


def _rally_points(text):
    """'R1=46.9995,8.0005,0 46.9996,8.0004' -> [{name, lat, lon, alt_m}, ...]; 'clear' -> []."""
    if text.strip() == "clear":
        return []
    out = []
    try:
        for i, tok in enumerate(text.split()):
            name, sep, rest = tok.rpartition("=")
            if sep and not name:
                raise ValueError("empty rally name")
            v = [float(x) for x in rest.split(",")]
            if len(v) not in (2, 3) or not all(math.isfinite(x) for x in v):
                raise ValueError("bad rally point")
            out.append({"name": name if sep else f"R{i + 1}", "lat": v[0], "lon": v[1],
                        "alt_m": v[2] if len(v) == 3 else 0.0})
        if not out:
            raise ValueError("no rally points")
    except ValueError:
        sys.exit('backup spots must look like "R1=46.9995,8.0005 R2=46.9996,8.0004,0" (lat,lon[,alt_m]) or "clear"')
    return out


def _fence_text(info):
    f = info.get("fence")
    if not f:
        return "geofence: none (PX4's own circle only)"
    lines = [
        f"geofence: {len(f['inclusion'])} corners, {len(f.get('exclusions') or [])} no-fly areas, "
        f"max {f.get('max_altitude_m', 0):g} m, cruise floor {f.get('min_cruise_altitude_m') or 0:g} m, "
        f"return-home {f.get('rtl_return_alt_m') or 0:g} m"
        + (f"  (by {f['by']} {f['updated']})" if f.get("by") else ""),
    ]
    rps = f.get("rally_points") or []
    lines.append(f"backup landing spots: {len(rps)}" + ("" if rps else "  (RTL lands at home)"))
    for rp in rps:
        lines.append(f"  {rp['name']:<10} {rp['lat']:.7f},{rp['lon']:.7f}  alt {rp.get('alt_m') or 0:g} m")
    for n, s in sorted((info.get("drones") or {}).items()):
        if not s.get("applies"):
            state = "n/a (home not inside the fence)"
        elif s.get("onboard"):
            state = (f"Onboard PX4 synced \u2713  hash {s.get('hash')}  {s.get('points') or 0} fence points, "
                     f"{s.get('rally_points') or 0} rally, RTL {s.get('rtl_return_alt_m') if s.get('rtl_return_alt_m') is not None else '-'} m")
        elif s.get("onboard_error"):
            state = f"NOT synced: {s['onboard_error']}"
        else:
            state = f"NOT synced yet (onboard {s.get('hash') or '-'} != configured {s.get('configured_hash')})"
        lines.append(f"{n:<8} {state}")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="droneos", description="Control DroneOS drones through the fleet API.")
    sub = ap.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("drones", help="fleet overview")
    s.add_argument("--json", action="store_true")
    s = sub.add_parser("status", help="one drone")
    s.add_argument("drone"); s.add_argument("--json", action="store_true")
    s = sub.add_parser("takeoff", help="take off in place (PX4 Takeoff)")
    s.add_argument("drone"); s.add_argument("--alt", type=float, default=10.0)
    s = sub.add_parser("goto", help="fly to N/E meters from PX4 Home")
    s.add_argument("drone"); s.add_argument("north", type=float); s.add_argument("east", type=float)
    s.add_argument("--alt", type=float); s.add_argument("--heading", type=float); s.add_argument("--speed", type=float)
    s = sub.add_parser("hold", help="stop and hover in place (PX4 Hold)")
    s.add_argument("drone")
    s = sub.add_parser("orbit", help="circle a point N/E meters from PX4 Home, nose to the centre")
    s.add_argument("drone"); s.add_argument("north", type=float); s.add_argument("east", type=float)
    s.add_argument("--radius", type=float, default=20.0); s.add_argument("--speed", type=float, default=3.0)
    s.add_argument("--alt", type=float); s.add_argument("--ccw", action="store_true", help="counter-clockwise")
    s = sub.add_parser("patrol", help="fly a route onboard, then return home and land")
    s.add_argument("drone"); s.add_argument("route", help='points "north,east north,east ..." in meters from PX4 Home, or "map" for the shared route')
    s.add_argument("--alt", type=float, default=30.0); s.add_argument("--loops", type=int, default=1)
    s.add_argument("--speed", type=float, help="m/s, 1-8 (default 5)")
    s.add_argument("--hold", type=float, default=0.0, help="seconds to hover at each point")
    s = sub.add_parser("route", help="show or set the drone's shared patrol route (the points on the map)")
    s.add_argument("drone"); s.add_argument("points", nargs="?", help='"north,east north,east ..." or "clear"')
    for name, h in [("land", "land here"), ("home", "return home and land"), ("arm", "arm"), ("disarm", "disarm")]:
        p_cmd = sub.add_parser(name, help=h)
        p_cmd.add_argument("drone")
        if name == "land":
            p_cmd.add_argument("--force", action="store_true", help="override the landing-zone check and land in place")
    s = sub.add_parser("kill", help="EMERGENCY: cut motors, drone falls")
    s.add_argument("drone"); s.add_argument("--yes", action="store_true", help="confirm")
    s = sub.add_parser("control", help="take or release control of a drone")
    s.add_argument("drone"); s.add_argument("action", choices=["take", "release"]); s.add_argument("--force", action="store_true")
    s = sub.add_parser("dispatch", help="send the drone to an incident (Dispatch job)")
    s.add_argument("drone"); s.add_argument("incident"); s.add_argument("--alt", type=float, default=50.0)
    s = sub.add_parser("start", help="start a job of any plugin")
    s.add_argument("drone"); s.add_argument("plugin"); s.add_argument("args", nargs="*", help="key=value (numbers become numbers)")
    s = sub.add_parser("plugins", help="installed plugins (job types); install/remove one live")
    s.add_argument("action", nargs="?", choices=["list", "install", "remove"], default="list")
    s.add_argument("what", nargs="?", help="install: manifest file (droneos-plugin.json); remove: plugin id")
    s.add_argument("--rotate-token", action="store_true", help="install: issue a new token (the old one stops working)")
    sub.add_parser("me", help="who you are")
    s = sub.add_parser("operators", help="operator accounts (admins): list, add, role, token, remove")
    s.add_argument("action", nargs="?", choices=["list", "add", "role", "token", "remove"], default="list")
    s.add_argument("name", nargs="?")
    s.add_argument("new_role", nargs="?", help="role: the new role")
    s.add_argument("--role", default="pilot", choices=["admin", "pilot", "viewer"], help="add: the role")
    s = sub.add_parser("job", help="the drone's current job")
    s.add_argument("drone")
    s = sub.add_parser("jobs", help="finished jobs and how they ended")
    s.add_argument("--drone"); s.add_argument("-n", type=int, default=10)
    s = sub.add_parser("flights", help="recorded post-flight reports and FAA exports")
    s.add_argument("flight_id", nargs="?", help='flight id (or "show <id>" / "list")')
    s.add_argument("target_id", nargs="*", help="flight id(s) for `flights show <id>` / `flights bundle <id...>`")
    s.add_argument("--drone"); s.add_argument("-n", type=int, default=20)
    fg = s.add_mutually_exclusive_group()
    fg.add_argument("--json", action="store_true", help="JSON output")
    fg.add_argument("--csv", action="store_true", help="FAA telemetry CSV export (requires flight_id)")
    fg.add_argument("--raw", action="store_true", help="raw .jsonl telemetry export (requires flight_id)")
    s.add_argument("-o", "--output", help="write output to file instead of stdout")
    s = sub.add_parser("log", help="command log")
    s.add_argument("--drone"); s.add_argument("-n", type=int, default=20)
    s = sub.add_parser("preflight", help="BVLOS pre-flight readiness checks for a drone")
    s.add_argument("drone"); s.add_argument("--json", action="store_true")
    s = sub.add_parser("bvlos", help="BVLOS Mode on/off, freeze the release, Remote ID attestation")
    s.add_argument("action", nargs="?", choices=["status", "on", "off", "freeze", "unfreeze", "attest"], default="status")
    s.add_argument("args", nargs="*", help="attest: DRONE MODULE SERIAL")
    s.add_argument("--json", action="store_true")
    s = sub.add_parser("geofence", help="property fence, cruise floor, backup landing spots, onboard sync")
    s.add_argument("action", nargs="?", choices=["status", "set-rally", "set-floor", "sync"], default="status")
    s.add_argument("value", nargs="?", help='set-rally: "R1=LAT,LON[,ALT] ..." or "clear"; set-floor: meters')
    s.add_argument("--rtl", type=float, help="set-floor: return-home altitude, m (>= the floor)")
    s.add_argument("--wait", type=float, default=10.0, help="seconds to wait for the drones to load it (0 = don't)")
    s.add_argument("--json", action="store_true")
    for p in sub.choices.values():
        if p.prog.split()[-1] in ("takeoff", "goto", "land", "home", "patrol"):
            p.add_argument("--no-wait", action="store_true")

    a = ap.parse_args(argv)
    try:
        c = Client()
        if a.cmd == "drones":
            ds = fleet(c)
            print(json.dumps(ds, indent=2) if a.json else "\n".join(_row(d) for d in ds) or "no drones")
        elif a.cmd == "status":
            d = Drone(a.drone, c).state()
            print(json.dumps(d, indent=2) if a.json else _row(d))
        elif a.cmd == "me":
            m = c.request("GET", "/api/v1/me")
            print(f"{m['operator']} ({m.get('role', '?')})")
        elif a.cmd == "operators":
            if a.action != "list" and not a.name:
                ap.error(f"operators {a.action} needs a name")
            if a.action == "list":
                for o in c.request("GET", "/api/v1/operators"):
                    src = {"account": f"added by {o.get('by')}", "file": "tokens file"}.get(o["source"], f"plugin {o.get('plugin')}")
                    print(f"{o['name']:<12} {o['role']:<7} {src}")
            elif a.action == "add":
                r = c.request("POST", "/api/v1/operators", {"name": a.name, "role": a.role})
                print(f"added {r['name']} ({r['role']})\ntoken (shown once; give it to them privately): {r['token']}")
            elif a.action == "role":
                if a.new_role not in ("admin", "pilot", "viewer"):
                    ap.error("operators role NAME admin|pilot|viewer")
                r = c.request("PATCH", f"/api/v1/operators/{a.name}", {"role": a.new_role})
                print(f"{r['name']} is now {r['role']}")
            elif a.action == "token":
                r = c.request("POST", f"/api/v1/operators/{a.name}/token")
                print(f"new token for {r['name']} (the old one no longer works): {r['token']}")
            else:
                c.request("DELETE", f"/api/v1/operators/{a.name}")
                print(f"removed {a.name}")
        elif a.cmd == "plugins" and a.action == "install":
            if not a.what:
                ap.error("plugins install needs a manifest file")
            r = c.request("POST", "/api/v1/plugins" + ("?rotate_token=true" if a.rotate_token else ""),
                          json.loads(open(a.what).read()))
            p = r["plugin"]
            print(f"{'installed' if r['created'] else 'updated'} {p['id']} ({p['name']}), flies as {p['operator']}"
                  + ("" if r["reachable"] else "; its service isn't answering yet"))
            if r.get("token"):
                print(f"token (shown once; put it in the plugin's config): {r['token']}")
        elif a.cmd == "plugins" and a.action == "remove":
            if not a.what:
                ap.error("plugins remove needs a plugin id")
            c.request("DELETE", f"/api/v1/plugins/{a.what}")
            print(f"removed {a.what}")
        elif a.cmd == "plugins":
            for p in c.request("GET", "/api/v1/plugins"):
                print(f"{p['id']:<10} {p.get('name', ''):<12} {p.get('version') or '':<7} {p.get('source') or '':<9} "
                      f"{p.get('description') or ''}")
        elif a.cmd == "jobs":
            q = f"?limit={a.n}" + (f"&drone={a.drone}" if a.drone else "")
            for j in c.request("GET", "/api/v1/jobs" + q):
                print(f"{j['ended']}  {j['drone']:<8} {j['plugin']:<9} {j['result']:<10} by {j['operator']:<8} {j.get('reason','')}")
        elif a.cmd == "flights":
            if a.flight_id == "bundle":
                if not a.target_id:
                    ap.error("flights bundle needs one or more flight IDs")
                out_dir = Path(a.output or ".")
                out_dir.mkdir(parents=True, exist_ok=True)
                for bid in a.target_id:
                    data = flight_bundle(bid, client=c)
                    p = out_dir / f"{bid}.bundle.zip"
                    p.write_bytes(data)
                    print(f"wrote {p} ({len(data)} bytes, sha256 {hashlib.sha256(data).hexdigest()[:16]}...)")
                return
            fid = (a.target_id[0] if a.target_id else None) if a.flight_id == "show" else (None if a.flight_id == "list" else a.flight_id)
            if a.flight_id == "show" and not fid:
                ap.error("flights show needs a flight ID")
            if not fid:
                if a.csv or a.raw:
                    ap.error("--csv and --raw require a flight ID")
                rs = flights(drone=a.drone, limit=a.n, client=c)
                text = json.dumps(rs, indent=2) if a.json else ("\n".join(_flight_row(r) for r in rs) or "no flights")
            else:
                fmt = "csv" if a.csv else ("raw" if a.raw else "json")
                res = flight(fid, fmt=fmt, client=c)
                if fmt in ("csv", "raw"):
                    text = res.rstrip("\n")
                else:
                    text = json.dumps(res, indent=2) if a.json else _flight_detail(res)
            if a.output:
                out_text = text + ("\n" if not text.endswith("\n") else "")
                Path(a.output).write_text(out_text, encoding="utf-8")
                print(f"wrote {a.output} ({len(out_text.encode('utf-8'))} bytes)")
            else:
                print(text)
        elif a.cmd == "preflight":
            r = preflight(a.drone, client=c)
            print(json.dumps(r, indent=2) if a.json else _preflight_text(r))
            if not r["ready"]:
                sys.exit(3)
        elif a.cmd == "bvlos":
            if a.action == "attest":
                if len(a.args) != 3:
                    ap.error("bvlos attest needs DRONE MODULE SERIAL")
                res = attest_remote_id(*a.args, client=c)
            elif a.action in ("on", "off"):
                res = set_bvlos(a.action == "on", client=c)
            elif a.action == "freeze":
                res = freeze_bvlos(client=c)
            elif a.action == "unfreeze":
                res = unfreeze_bvlos(client=c)
            else:
                res = bvlos(client=c)
            if a.json or a.action != "status":
                print(json.dumps(res, indent=2))
            else:
                m = res["manifest"]
                print(f"BVLOS Mode {'ON' if res['enabled'] else 'off'} (by {res.get('by') or '-'}, {res.get('updated') or '-'})")
                print(f"release {m.get('release')} manifest {m['hash']}{' (frozen)' if res.get('frozen') else ''}: "
                      f"PX4 {m.get('px4_firmware_version')}, fleet API {m.get('git_sha') or 'not pinned'}, "
                      f"drone_core {m.get('drone_core_git_sha') or 'not pinned'}, {len(m.get('px4_params') or {})} PX4 params")
                if res.get("attested"):
                    print("Remote ID attested on: " + ", ".join(res["attested"]))
        elif a.cmd == "geofence":
            if a.action in ("set-rally", "set-floor") and a.value is None:
                ap.error(f"geofence {a.action} needs a value")
            if a.action == "set-rally":
                set_rally_points(_rally_points(a.value), client=c)
            elif a.action == "set-floor":
                try:
                    floor = float(a.value)
                except ValueError:
                    ap.error("geofence set-floor needs meters, e.g. 25")
                set_cruise_floor(floor, a.rtl, client=c)
            elif a.action == "sync":
                sync_geofence(client=c)
            waited = a.action != "status" and a.wait > 0
            info = wait_geofence_synced(a.wait, client=c) if waited else geofence(c)
            print(json.dumps(info, indent=2) if a.json else _fence_text(info))
            if waited and (geofence_synced(info) is False or info.get("error")):
                sys.exit(3)
        elif a.cmd == "log":
            q = f"?limit={a.n}" + (f"&drone={a.drone}" if a.drone else "")
            for e in reversed(c.request("GET", "/api/v1/log" + q)):
                args = " " + json.dumps(e["args"]) if e.get("args") else ""
                print(f"{e['time']}  {e['operator']:<8} {e.get('drone') or '':<8} {e['command']}{args}  "
                      f"{'ok' if e['ok'] else 'FAILED'}  {e.get('message','')}")
        else:
            parsed_route = None
            if a.cmd == "patrol" and a.route != "map":
                parsed_route = _points(a.route)
            elif a.cmd == "route" and a.points and a.points != "clear":
                parsed_route = _points(a.points)
            if a.cmd == "kill" and not a.yes:
                sys.exit("kill cuts the motors and the drone falls. Re-run with --yes to confirm.")
            d = Drone(a.drone, c)
            wait = not getattr(a, "no_wait", False)
            if a.cmd == "takeoff":
                d.takeoff(a.alt, wait=wait)
            elif a.cmd == "goto":
                d.goto(a.north, a.east, a.alt, a.heading, wait=wait, speed=a.speed)
            elif a.cmd == "hold":
                print(d.hold())
            elif a.cmd == "orbit":
                print(d.orbit(a.north, a.east, a.radius, a.speed, a.alt, clockwise=not a.ccw))
            elif a.cmd == "patrol":
                j = d.patrol(parsed_route, a.alt, a.loops, a.hold, wait=wait, speed=a.speed)
                if wait and j:
                    print(f"patrol {j['result']}: {j.get('reason', '')}")
                elif j:
                    print(f"patrol job {j['id']} started: {j.get('text', '')}")
            elif a.cmd == "dispatch":
                j = d.dispatch(a.incident, a.alt)
                print(f"dispatch job {j['id']} started: {j.get('text', '')}")
            elif a.cmd == "start":
                args = {}
                for kv in a.args:
                    k, _, v = kv.partition("=")
                    try:
                        args[k] = float(v) if "." in v or v.lstrip("-").isdigit() else v
                    except ValueError:
                        args[k] = v
                j = c.request("POST", f"/api/v1/drones/{a.drone}/job", {"plugin": a.plugin, "args": args}, timeout=200)   # may wait for a takeoff
                print(f"{a.plugin} job {j['id']} started: {j.get('text', '')}")
            elif a.cmd == "job":
                j = d.job()
                print(f"{a.drone}: no job" if not j else f"{a.drone}: {j['plugin']} job since {j['started']} by {j['operator']}  {j.get('text', '')}")
                return
            elif a.cmd == "route":
                if a.points:
                    d.set_route([] if a.points == "clear" else parsed_route)
                r = d.route()
                pts = " ".join(f"{n:g},{e:g}" for n, e in r["points"])
                print(f"{a.drone} route: {len(r['points'])} points  {pts or '(none)'}"
                      + (f"  (by {r['operator']} {r['updated']})" if r.get("operator") else ""))
                return
            elif a.cmd == "land":
                d.land(wait=wait, force=a.force)
            elif a.cmd == "home":
                d.return_home(wait=wait)
            elif a.cmd == "arm":
                d.arm()
            elif a.cmd == "disarm":
                d.disarm()
            elif a.cmd == "kill":
                d.kill()
            elif a.cmd == "control":
                d.take_control(a.force) if a.action == "take" else d.release_control()
            print(_row(d.state()))
    except DroneError as e:
        sys.exit(f"error: {e}")
    except KeyboardInterrupt:
        sys.exit("interrupted (the drone keeps its last command)")


if __name__ == "__main__":
    main()
