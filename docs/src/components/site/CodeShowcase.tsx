"use client";

import React, { useState } from "react";
import { Check, Copy } from "lucide-react";

interface CodeTab {
  id: string;
  label: string;
  filename: string;
  code: string;
}

const CODE_TABS: CodeTab[] = [
  {
    id: "cli",
    label: "CLI",
    filename: "terminal — droneos",
    code: `# Inspect live fleet state and 13-check BVLOS readiness
droneos drones
droneos preflight drone1

# Arm, climb 30 m above Home, fly an onboard patrol, and land
droneos takeoff drone1 --alt 30
droneos patrol drone1 "40,0 40,30 -10,30" --alt 30 --loops 2

# Export signed FAA waiver evidence bundle (.zip + SHA256SUMS)
droneos flights bundle 20261216T200948Z_drone1 -o ./evidence`,
  },
  {
    id: "sdk",
    label: "Python SDK",
    filename: "sortie.py",
    code: `from droneos import Drone, fleet, geofence, geofence_synced

for d in fleet():
    print(d["name"], d["mode"], f"{d['battery']['percent']}%")

assert geofence_synced(geofence()), "Onboard PX4 fence not synced"

with Drone("drone1") as drone:
    drone.takeoff(altitude=25.0)
    for north, east in [(40, 0), (40, 30), (0, 30), (0, 0)]:
        drone.goto(north, east, speed=5.0)
    drone.land()  # context exit releases single-pilot control lock`,
  },
  {
    id: "plugin",
    label: "Job Plugin",
    filename: "plugins/inspect/service.py",
    code: `from droneos.plugin import Plugin, arg

plugin = Plugin("inspect")

@plugin.job(text=lambda a: f"circle N{a['north']:g} E{a['east']:g}")
def inspect(
    job,
    north: float,
    east: float,
    radius: float = arg(20.0, min=5, max=100),
    minutes: float = arg(2.0, min=0.2, max=30),
):
    job.climb(40)
    job.drone.orbit(north, east, radius=radius)
    for _ in range(int(minutes * 6)):
        job.photo()
        job.sleep(10)
    job.home()
    return f"{len(job.report['photos'])} photos"

app = plugin.app`,
  },
  {
    id: "api",
    label: "Fleet API",
    filename: "HTTP /api/v1",
    code: `# Query 13-check pre-flight gate for drone1
curl -sS -H "Authorization: Bearer ***" \\
  http://127.0.0.1:8090/api/v1/drones/drone1/preflight

# Claim single-pilot control lock, then command reposition (N/E m from Home)
curl -sS -X POST -H "Authorization: Bearer ***" \\
  http://127.0.0.1:8090/api/v1/drones/drone1/control

curl -sS -X POST -H "Authorization: Bearer ***" \\
  -H "Content-Type: application/json" \\
  -d '{"north": 80.0, "east": -40.0, "altitude": 30.0, "speed": 5.0}' \\
  http://127.0.0.1:8090/api/v1/drones/drone1/goto`,
  },
];

export default function CodeShowcase() {
  const [activeIndex, setActiveIndex] = useState(0);
  const [copied, setCopied] = useState(false);
  const active = CODE_TABS[activeIndex];

  const handleCopy = async () => {
    try {
      await navigator.clipboard.writeText(active.code);
      setCopied(true);
      window.setTimeout(() => setCopied(false), 1800);
    } catch {
      // Ignore clipboard permission errors in restricted contexts
    }
  };

  const handleKeyDown = (e: React.KeyboardEvent<HTMLDivElement>) => {
    if (e.key === "ArrowRight") {
      e.preventDefault();
      setActiveIndex((prev) => (prev + 1) % CODE_TABS.length);
      setCopied(false);
    } else if (e.key === "ArrowLeft") {
      e.preventDefault();
      setActiveIndex((prev) => (prev - 1 + CODE_TABS.length) % CODE_TABS.length);
      setCopied(false);
    }
  };

  return (
    <div className="overflow-hidden rounded-xl border border-border bg-[#05070a] text-[#e7eef5] shadow-[var(--frame-shadow)]">
      <div className="flex items-center justify-between gap-3 border-b border-white/10 bg-[#080c12] px-4 sm:px-5">
        <div
          role="tablist"
          aria-label="Control surface code examples"
          onKeyDown={handleKeyDown}
          className="flex items-center gap-1 overflow-x-auto"
        >
          {CODE_TABS.map((tab, idx) => {
            const isActive = idx === activeIndex;
            return (
              <button
                key={tab.id}
                type="button"
                role="tab"
                id={`code-tab-${tab.id}`}
                aria-selected={isActive}
                aria-controls={`code-panel-${tab.id}`}
                tabIndex={isActive ? 0 : -1}
                onClick={() => {
                  setActiveIndex(idx);
                  setCopied(false);
                }}
                className={`relative cursor-pointer whitespace-nowrap px-3 py-3 font-mono text-xs font-medium tracking-wide transition-colors ${
                  isActive
                    ? "text-white"
                    : "text-slate-400 hover:text-white"
                }`}
              >
                {tab.label}
                {isActive && (
                  <span
                    aria-hidden="true"
                    className="absolute inset-x-0 bottom-0 h-0.5 bg-[#22d3ee]"
                  />
                )}
              </button>
            );
          })}
        </div>

        <button
          type="button"
          onClick={handleCopy}
          className="inline-flex h-7 shrink-0 cursor-pointer items-center gap-1.5 rounded-full border border-white/15 bg-white/6 px-3 font-mono text-[11px] text-slate-300 transition-colors hover:border-white/30 hover:bg-white/12 hover:text-white"
          aria-label="Copy code snippet"
        >
          {copied ? (
            <>
              <Check className="h-3 w-3 text-[#34d399]" aria-hidden="true" />
              <span>Copied</span>
            </>
          ) : (
            <>
              <Copy className="h-3 w-3" aria-hidden="true" />
              <span>Copy</span>
            </>
          )}
        </button>
      </div>

      <div className="flex items-center justify-between border-b border-white/[0.06] bg-[#070a0f] px-5 py-2.5 font-mono text-[11px] tracking-wide text-slate-400">
        <span>{active.filename}</span>
        <span>HTTP &amp; WebSocket · :8090</span>
      </div>

      <div
        role="tabpanel"
        id={`code-panel-${active.id}`}
        aria-labelledby={`code-tab-${active.id}`}
        className="overflow-x-auto p-5 sm:p-6"
      >
        <pre className="m-0 font-mono text-[13px] leading-6 text-[#e7eef5]">
          <code>{active.code}</code>
        </pre>
      </div>
    </div>
  );
}
