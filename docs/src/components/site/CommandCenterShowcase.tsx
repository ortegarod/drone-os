"use client";

import React, { useState } from "react";
import Link from "next/link";
import { ArrowRight } from "lucide-react";

interface ScreenSpec {
  id: string;
  label: string;
  route: string;
  imageStem: string;
  alt: string;
  summary: string;
  docHref: string;
  docLabel: string;
}

const SCREENS: ScreenSpec[] = [
  {
    id: "fleet",
    label: "Fleet",
    route: "/fleet",
    imageStem: "fleet-overview",
    alt: "Command Center Fleet screen showing 3 drones in Gazebo Baylands, drone1 health inspector, and live activity log",
    summary:
      "Watch every aircraft on one live satellite map with real-time battery, GPS, link, and geofence health. Click any drone to inspect telemetry or review the command log without pulling pilot control away from an active flight.",
    docHref: "/docs/web-interface/command-center",
    docLabel: "Command Center overview",
  },
  {
    id: "fly",
    label: "Fly",
    route: "/fly/:drone",
    imageStem: "fly-live",
    alt: "Command Center Fly cockpit showing live front camera stream, Baylands map, telemetry safety bar, and manual flight controls",
    summary:
      "Fly manually with split map and onboard camera video, live object detection, active alerts, and explicit lost-link behavior. A single-pilot control lock and 2-second hold Emergency Stop keep every handoff clear.",
    docHref: "/docs/web-interface/command-center",
    docLabel: "Cockpit & flight controls",
  },
  {
    id: "plan",
    label: "Plan",
    route: "/plan",
    imageStem: "plan-mission",
    alt: "Command Center Plan screen configuring a 60x40 m Inspect photo grid inside the Baylands geofence",
    summary:
      "Configure Patrol, Inspect, Search, Follow, and Dispatch jobs directly on the map. Routes validate live against your stopping-margin geofence and altitude band before you ever reach preflight.",
    docHref: "/docs/architecture/plugins",
    docLabel: "Job plugins architecture",
  },
  {
    id: "preflight",
    label: "Preflight",
    route: "/plan/preflight",
    imageStem: "preflight-checklist",
    alt: "Command Center Preflight screen displaying the 13-check BVLOS readiness gate for drone1",
    summary:
      "Catch bad parameters, missing geofences, or stale ADS-B feeds on the ground. Thirteen automated checks verify 33 pinned PX4 settings, battery reserves, and onboard loggers before launch unlocks.",
    docHref: "/docs/operations/preflight",
    docLabel: "Pre-flight readiness checks",
  },
  {
    id: "geofence",
    label: "Geofence",
    route: "/settings",
    imageStem: "settings-geofence",
    alt: "Command Center Settings screen editing a 4-corner property geofence synced onboard 3 drones",
    summary:
      "Draw property boundaries, altitude ceilings, cruise floors, and backup rally pads once. DroneOS computes the stopping-margin flight area and verifies the exact polygon hash loaded on every flight controller.",
    docHref: "/docs/operations/bvlos-safety",
    docLabel: "Geofence & rally-point sync",
  },
  {
    id: "review",
    label: "Review",
    route: "/review",
    imageStem: "flight-review",
    alt: "Command Center Review screen replaying a recorded Baylands flight with scrubbable timeline and FAA bundle export",
    summary:
      "Replay GPS tracks against a synchronized timeline of pilot commands, mode changes, and alerts. Export MAVLink ULogs, FAA CSVs, and SHA-256 verified .bundle.zip evidence archives in one click.",
    docHref: "/docs/operations/bvlos-safety",
    docLabel: "Flight logs & FAA bundles",
  },
];

export default function CommandCenterShowcase() {
  const [activeIndex, setActiveIndex] = useState(0);
  const current = SCREENS[activeIndex];

  const handleKeyDown = (e: React.KeyboardEvent<HTMLDivElement>) => {
    if (e.key === "ArrowRight") {
      e.preventDefault();
      setActiveIndex((prev) => (prev + 1) % SCREENS.length);
    } else if (e.key === "ArrowLeft") {
      e.preventDefault();
      setActiveIndex((prev) => (prev - 1 + SCREENS.length) % SCREENS.length);
    }
  };

  return (
    <div>
      <div className="flex flex-col gap-6 xl:flex-row xl:items-end xl:justify-between">
        <div className="max-w-xl">
          <h2 className="text-3xl font-semibold tracking-tight text-foreground sm:text-4xl">
            Run every sortie from preflight to FAA evidence in one browser.
          </h2>
          <p className="mt-3 text-base leading-relaxed text-muted-foreground sm:text-lg">
            Monitor a multi-drone fleet, validate routes against live geofences, clear the 13-check launch gate, fly with live onboard video, and export signed flight records.
          </p>
        </div>

        <div
          role="tablist"
          aria-label="Command Center screens"
          onKeyDown={handleKeyDown}
          className="inline-flex max-w-full shrink-0 gap-1 overflow-x-auto rounded-xl border border-border bg-card p-1 self-start xl:self-auto"
        >
          {SCREENS.map((screen, idx) => {
            const isActive = idx === activeIndex;
            return (
              <button
                key={screen.id}
                type="button"
                role="tab"
                id={`cc-tab-${screen.id}`}
                aria-selected={isActive}
                aria-controls={`cc-panel-${screen.id}`}
                tabIndex={isActive ? 0 : -1}
                onClick={() => setActiveIndex(idx)}
                className={`cursor-pointer whitespace-nowrap rounded-lg px-2.5 py-1.5 text-xs font-medium transition-colors sm:px-3.5 sm:py-2 sm:text-sm ${
                  isActive
                    ? "bg-primary text-primary-foreground"
                    : "text-muted-foreground hover:bg-accent hover:text-foreground"
                }`}
              >
                {screen.label}
              </button>
            );
          })}
        </div>
      </div>

      <div
        role="tabpanel"
        id={`cc-panel-${current.id}`}
        aria-labelledby={`cc-tab-${current.id}`}
        className="mt-8 overflow-hidden rounded-2xl border border-border bg-card shadow-[var(--frame-shadow)]"
      >
        <div className="flex items-center justify-between gap-4 border-b border-border bg-muted/50 px-4 py-2.5">
          <div className="flex items-center gap-2">
            <span className="h-2.5 w-2.5 rounded-full bg-border" aria-hidden="true" />
            <span className="h-2.5 w-2.5 rounded-full bg-border" aria-hidden="true" />
            <span className="h-2.5 w-2.5 rounded-full bg-border" aria-hidden="true" />
            <span className="ml-2 font-mono text-xs text-muted-foreground">
              Command Center · {current.route}
            </span>
          </div>
          <span className="hidden font-mono text-xs text-muted-foreground sm:inline">
            Gazebo Baylands · 3-drone SITL
          </span>
        </div>

        <div className="bg-[#05070a]">
          <picture key={current.imageStem}>
            <source
              srcSet={`/images/command-center/${current.imageStem}.webp`}
              type="image/webp"
            />
            <img
              src={`/images/command-center/${current.imageStem}.png`}
              alt={current.alt}
              width={1920}
              height={1080}
              className="block h-auto w-full"
            />
          </picture>
        </div>

        <div className="flex flex-col justify-between gap-4 border-t border-border bg-card px-5 py-4 sm:flex-row sm:items-center sm:px-6">
          <p className="max-w-3xl text-sm leading-relaxed text-muted-foreground">
            <strong className="font-semibold text-foreground">{current.label}:</strong>{" "}
            {current.summary}
          </p>
          <Link
            href={current.docHref}
            className="inline-flex shrink-0 items-center gap-1.5 text-sm font-medium text-primary no-underline hover:underline"
          >
            <span>{current.docLabel}</span>
            <ArrowRight className="h-4 w-4" aria-hidden="true" />
          </Link>
        </div>
      </div>
    </div>
  );
}
