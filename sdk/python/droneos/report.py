"""A job report as one HTML page a customer can read: summary, map of where each photo was taken,
findings, photo grid with time and GPS position, and the event log.

Works for any job that takes photos (roofs, solar, towers, sites...): nothing in here is specific to
one kind of inspection. A job can set report["title"] / report["site"] (or args "title" / "site") to
name what was inspected. No network: the map is drawn from the drone's own north/east positions.

    from droneos.report import render_html
    html = render_html(report)                      # photos linked as photos/<n>.jpg
    html = render_html(report, photos_dir=job_dir)  # photos embedded: one file to send
"""

import base64
import calendar
import html
import time
from pathlib import Path

__all__ = ["render_html"]

SEVERITY_ORDER = ("urgent", "major", "minor", "note")
_SEV_COLOR = {"urgent": "#b00020", "major": "#d9480f", "minor": "#e8a400", "note": "#5c7080"}


def _e(v):
    return html.escape("" if v is None else str(v), quote=True)


def _ts(s):
    try:
        return calendar.timegm(time.strptime(s, "%Y-%m-%dT%H:%M:%SZ"))
    except (TypeError, ValueError):
        return None


def _when(s, seconds=False):
    """'2026-11-27T05:30:10Z' -> '2026-11-27 05:30 UTC' (or with seconds); anything else as given."""
    t = _ts(s)
    if t is None:
        return _e(s)
    return time.strftime("%Y-%m-%d %H:%M:%S UTC" if seconds else "%Y-%m-%d %H:%M UTC", time.gmtime(t))


def _duration(r):
    a, b = _ts(r.get("started")), _ts(r.get("ended"))
    if a is None or b is None or b < a:
        return None
    m, s = divmod(int(b - a), 60)
    return f"{m} min {s:02d} s" if m else f"{s} s"


def _num(v, nd=1, unit=""):
    if v is None:
        return "—"
    try:
        return f"{float(v):.{nd}f}{unit}"
    except (TypeError, ValueError):
        return _e(v)


def _latlon(p):
    if p.get("lat") is None or p.get("lon") is None:
        return None
    return f"{float(p['lat']):.6f}, {float(p['lon']):.6f}"


def _map_svg(photos, size=360, pad=28):
    """Top-down plot of photo positions (north up), PX4 Home marked H. Empty string if none are known."""
    pts = [(int(p["n"]), float(p["north"]), float(p["east"])) for p in photos
           if p.get("north") is not None and p.get("east") is not None]
    if not pts:
        return ""
    ns, es = [n for _, n, _ in pts] + [0.0], [e for _, _, e in pts] + [0.0]
    span = max(max(ns) - min(ns), max(es) - min(es), 10.0)
    cn, ce = (max(ns) + min(ns)) / 2, (max(es) + min(es)) / 2
    k = (size - 2 * pad) / span
    mid = pad + (size - 2 * pad) / 2

    def xy(n, e):
        return mid + (e - ce) * k, mid - (n - cn) * k

    out = [f'<svg viewBox="0 0 {size} {size}" width="{size}" height="{size}" role="img" '
           f'aria-label="Where each photo was taken">',
           f'<rect width="{size}" height="{size}" fill="#f4f6f8" rx="6"/>']
    line = " ".join(f"{x:.1f},{y:.1f}" for x, y in (xy(n, e) for _, n, e in pts))
    out.append(f'<polyline points="{line}" fill="none" stroke="#9aa5b1" stroke-width="1.5" stroke-dasharray="4 3"/>')
    hx, hy = xy(0.0, 0.0)
    out.append(f'<rect x="{hx - 7:.1f}" y="{hy - 7:.1f}" width="14" height="14" fill="#2b8a3e" rx="2"/>'
               f'<text x="{hx:.1f}" y="{hy + 4:.1f}" text-anchor="middle" font-size="10" fill="#fff">H</text>')
    for num, n, e in pts:
        x, y = xy(n, e)
        out.append(f'<a href="#photo-{num}"><circle cx="{x:.1f}" cy="{y:.1f}" r="9" fill="#1c7ed6"/>'
                   f'<text x="{x:.1f}" y="{y + 3.5:.1f}" text-anchor="middle" font-size="10" fill="#fff">{num}</text></a>')
    bar = next(b for b in (1000, 500, 200, 100, 50, 20, 10, 5, 2, 1) if b <= span / 2)
    out.append(f'<line x1="{pad}" y1="{size - 12}" x2="{pad + bar * k:.1f}" y2="{size - 12}" stroke="#333" stroke-width="2"/>'
               f'<text x="{pad}" y="{size - 16}" font-size="10" fill="#333">{bar} m</text>'
               f'<text x="{size - 14}" y="20" text-anchor="middle" font-size="12" fill="#333">N↑</text>')
    out.append("</svg>")
    return "".join(out)


def _img_src(n, photos_dir):
    if photos_dir is not None:
        p = Path(photos_dir) / f"{int(n)}.jpg"
        if p.is_file():
            return "data:image/jpeg;base64," + base64.b64encode(p.read_bytes()).decode()
    return f"photos/{int(n)}.jpg"


_STD_PHOTO_KEYS = {"n", "time", "north", "east", "altitude", "heading", "lat", "lon", "alt_msl", "hdop"}

_CSS = """
body{font-family:-apple-system,Segoe UI,Roboto,Helvetica,Arial,sans-serif;color:#1f2933;margin:0;background:#fff}
main{max-width:980px;margin:0 auto;padding:28px 20px 48px}
h1{font-size:26px;margin:0 0 4px}h2{font-size:18px;margin:32px 0 10px;border-bottom:1px solid #e4e7eb;padding-bottom:6px}
.sub{color:#52606d;margin:0 0 18px}.status{display:inline-block;padding:2px 8px;border-radius:10px;font-size:12px;
background:#e3f2e8;color:#2b8a3e}.status.bad{background:#fde8e8;color:#b00020}
.cards{display:flex;flex-wrap:wrap;gap:10px}.card{border:1px solid #e4e7eb;border-radius:8px;padding:10px 14px;min-width:120px}
.card b{display:block;font-size:20px}.card span{color:#616e7c;font-size:12px}
.overview{display:flex;gap:22px;flex-wrap:wrap;align-items:flex-start}.summary{flex:1;min-width:260px}
table{border-collapse:collapse;width:100%;font-size:14px}td,th{border-bottom:1px solid #e4e7eb;padding:6px 8px;text-align:left;vertical-align:top}
.sev{font-weight:600;text-transform:uppercase;font-size:11px}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(280px,1fr));gap:14px}
figure{margin:0;border:1px solid #e4e7eb;border-radius:8px;overflow:hidden}figure img{width:100%;display:block;background:#eee}
figcaption{padding:8px 10px;font-size:12px;color:#3e4c59;line-height:1.5}figcaption b{color:#1f2933}
.muted{color:#7b8794}footer{margin-top:36px;color:#7b8794;font-size:12px}
@media print{main{padding:0}figure{break-inside:avoid}a{color:inherit;text-decoration:none}}
"""


def render_html(report, photos_dir=None):
    """The report as a self-contained HTML page (str). photos_dir: embed the photos from there."""
    r = report or {}
    args = r.get("args") or {}
    photos = [p for p in (r.get("photos") or []) if isinstance(p, dict) and p.get("n") is not None]
    findings = sorted((f for f in (r.get("findings") or []) if isinstance(f, dict)),
                      key=lambda f: (SEVERITY_ORDER.index(f.get("severity")) if f.get("severity") in SEVERITY_ORDER
                                     else len(SEVERITY_ORDER), f.get("n") or 0))
    title = r.get("title") or args.get("title") or f"{str(r.get('plugin') or 'Drone').capitalize()} inspection"
    site = r.get("site") or args.get("site")
    status = r.get("status") or "unknown"
    alts = [float(p["altitude"]) for p in photos if p.get("altitude") is not None]
    tagged = sum(1 for p in photos if _latlon(p))
    major = sum(1 for f in findings if f.get("severity") in ("urgent", "major"))

    h = ['<!doctype html><html lang="en"><head><meta charset="utf-8">',
         '<meta name="viewport" content="width=device-width,initial-scale=1">',
         f"<title>{_e(title)}</title><style>{_CSS}</style></head><body><main>",
         f"<h1>{_e(title)}</h1>",
         f'<p class="sub">{_e(site) + " · " if site else ""}{_when(r.get("started"))} · drone {_e(r.get("drone"))}'
         f'{" · operator " + _e(r.get("operator")) if r.get("operator") else ""} · '
         f'<span class="status{"" if status == "completed" else " bad"}">{_e(status)}</span></p>']

    cards = [(len(photos), "photos"), (f"{tagged}/{len(photos)}", "with GPS position"),
             (len(findings), "findings" + (f" ({major} major or urgent)" if major else "")),
             (_duration(r) or "—", "job time"), (_num(max(alts), 0, " m") if alts else "—", "highest photo, above Home")]
    h.append('<div class="overview"><div class="summary">')
    if r.get("summary"):
        h.append(f"<p>{_e(r['summary'])}</p>")
    h.append('<div class="cards">' + "".join(f'<div class="card"><b>{_e(v)}</b><span>{_e(k)}</span></div>'
                                              for v, k in cards) + "</div></div>")
    svg = _map_svg(photos)
    if svg:
        h.append(f'<div>{svg}<div class="muted" style="font-size:12px">Photo positions from PX4 Home (H), north up.</div></div>')
    h.append("</div>")

    h.append("<h2>Findings</h2>")
    if findings:
        h.append("<table><tr><th>#</th><th>Severity</th><th>Finding</th><th>Photo</th></tr>")
        for f in findings:
            sev = f.get("severity") or "note"
            ph = f'<a href="#photo-{int(f["photo"])}">#{int(f["photo"])}</a>' if f.get("photo") is not None else "—"
            h.append(f'<tr><td>{_e(f.get("n"))}</td><td class="sev" style="color:{_SEV_COLOR.get(sev, "#333")}">{_e(sev)}</td>'
                     f'<td>{_e(f.get("what"))}</td><td>{ph}</td></tr>')
        h.append("</table>")
    else:
        h.append('<p class="muted">No findings recorded. Review the photos below.</p>')

    h.append("<h2>Photos</h2>")
    if photos:
        h.append('<div class="grid">')
        for p in photos:
            n = int(p["n"])
            ll = _latlon(p)
            if ll:
                la, lo = float(p["lat"]), float(p["lon"])
                where = (f'<a href="https://www.openstreetmap.org/?mlat={la:.6f}&amp;mlon={lo:.6f}#map=20/{la:.6f}/{lo:.6f}">'
                         f"{_e(ll)}</a>")
            else:
                where = "no GPS position"
            extra = "".join(f"<br>{_e(k)}: {_e(v)}" for k, v in p.items() if k not in _STD_PHOTO_KEYS)
            h.append(f'<figure id="photo-{n}"><img loading="lazy" src="{_img_src(n, photos_dir)}" alt="Photo {n}">'
                     f"<figcaption><b>#{n}</b> · {_when(p.get('time'), True)}<br>{where}<br>"
                     f"{_num(p.get('altitude'), 1, ' m')} above Home · heading {_num(p.get('heading'), 0, '°')}"
                     f"{extra}</figcaption></figure>")
        h.append("</div>")
    else:
        h.append('<p class="muted">No photos.</p>')

    events = [ev for ev in (r.get("events") or []) if isinstance(ev, dict)]
    if events:
        h.append("<h2>Flight log</h2><table>")
        h.append("".join(f'<tr><td class="muted" style="white-space:nowrap;width:1%">{_when(ev.get("time"), True)}</td>'
                         f"<td>{_e(ev.get('what'))}</td></tr>" for ev in events))
        h.append("</table>")

    h.append(f'<footer>Report {_e(r.get("id"))} · generated by DroneOS {time.strftime("%Y-%m-%d %H:%M UTC", time.gmtime())}'
             f'{" · flight " + _e(r.get("flight")) if r.get("flight") else ""}</footer></main></body></html>')
    return "".join(h)
