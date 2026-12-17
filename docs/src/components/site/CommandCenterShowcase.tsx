"use client";

import React, { useEffect, useRef, useState } from "react";
import Link from "next/link";
import { Pause, Play } from "lucide-react";

interface ScreenSpec {
  id: string;
  index: string;
  label: string;
  route: string;
  imageStem: string;
  videoSrc?: string;
  alt: string;
  summary: string;
  docHref: string;
  docLabel: string;
}

const SCREENS: ScreenSpec[] = [
  {
    id: "fly",
    index: "01",
    label: "Fly",
    route: "/fly/drone1",
    imageStem: "fly-live",
    videoSrc: "/videos/hero-flight.mp4",
    alt: "Command Center Fly cockpit showing live Baylands flight video with front camera stream, object detection, satellite map, and manual controls",
    summary:
      "Pilot from a split map and onboard camera view with live object detection, safety alerts, and clear lost-link settings. A single-pilot control lock and 2-second hold Emergency Stop prevent conflicting commands.",
    docHref: "/docs/web-interface/command-center",
    docLabel: "Cockpit & flight controls",
  },
  {
    id: "fleet",
    index: "02",
    label: "Fleet",
    route: "/fleet",
    imageStem: "fleet-overview",
    alt: "Command Center Fleet screen showing 3 drones in Gazebo Baylands, drone1 health inspector, and live activity log",
    summary:
      "Track your drones on a live satellite map with battery, GPS, link, and geofence status. Click a drone to check telemetry or read the command log without taking control from an active flight.",
    docHref: "/docs/web-interface/command-center",
    docLabel: "Command Center overview",
  },
  {
    id: "plan",
    index: "03",
    label: "Plan",
    route: "/plan",
    imageStem: "plan-mission",
    alt: "Command Center Plan screen configuring a 60x40 m Inspect photo grid inside the Baylands geofence",
    summary:
      "Set up Patrol, Inspect, Search, Follow, and Dispatch jobs right on the map. DroneOS checks routes against your stopping-margin geofence and altitude limits before preflight.",
    docHref: "/docs/architecture/plugins",
    docLabel: "Job plugins architecture",
  },
  {
    id: "preflight",
    index: "04",
    label: "Preflight",
    route: "/plan/preflight",
    imageStem: "preflight-checklist",
    alt: "Command Center Preflight screen displaying the 13-check BVLOS readiness gate for drone1",
    summary:
      "Catch bad parameters, missing geofences, or stale ADS-B feeds on the ground. Thirteen checks verify 33 pinned flight settings, battery reserves, and onboard loggers before launch unlocks.",
    docHref: "/docs/operations/preflight",
    docLabel: "Pre-flight readiness checks",
  },
  {
    id: "geofence",
    index: "05",
    label: "Geofence",
    route: "/settings",
    imageStem: "settings-geofence",
    alt: "Command Center Settings screen editing a 4-corner property geofence synced onboard 3 drones",
    summary:
      "Draw property boundaries, altitude limits, and backup rally pads once. DroneOS computes the stopping-margin flight zone and checks the polygon hash stored on each drone.",
    docHref: "/docs/operations/bvlos-safety",
    docLabel: "Geofence & rally-point sync",
  },
  {
    id: "review",
    index: "06",
    label: "Review",
    route: "/review",
    imageStem: "flight-review",
    alt: "Command Center Review screen replaying a recorded Baylands flight with scrubbable timeline and FAA bundle export",
    summary:
      "Replay GPS tracks next to a timeline of pilot commands, flight modes, and alerts. Export ULog files, FAA CSVs, and SHA-256 verified .bundle.zip archives in one click.",
    docHref: "/docs/operations/bvlos-safety",
    docLabel: "Flight logs & FAA bundles",
  },
];

export default function CommandCenterShowcase() {
  const [activeIndex, setActiveIndex] = useState(0);
  const [videoPaused, setVideoPaused] = useState(false);
  const videoRef = useRef<HTMLVideoElement>(null);
  const current = SCREENS[activeIndex];

  useEffect(() => {
    const video = videoRef.current;
    if (!video || !current.videoSrc) return;

    video.muted = true;
    video.defaultMuted = true;

    const prefersReducedMotion = window.matchMedia(
      "(prefers-reduced-motion: reduce)"
    ).matches;

    if (prefersReducedMotion) {
      video.pause();
      setVideoPaused(true);
      return;
    }

    const playPromise = video.play();
    if (playPromise && typeof playPromise.catch === "function") {
      playPromise.catch(() => setVideoPaused(true));
    }
  }, [current.id, current.videoSrc]);

  const toggleVideo = () => {
    const video = videoRef.current;
    if (!video) return;
    if (video.paused) {
      video.play().then(
        () => setVideoPaused(false),
        () => setVideoPaused(true)
      );
    } else {
      video.pause();
      setVideoPaused(true);
    }
  };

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
    <div id="command-center" className="scroll-mt-24">
      <div className="flex flex-col gap-8 lg:flex-row lg:items-end lg:justify-between">
        <div className="max-w-2xl">
          <div className="font-mono text-[11px] font-medium tracking-[0.2em] text-primary uppercase">
            01 / Command Center
          </div>
          <h2 className="font-display mt-3 text-3xl font-bold tracking-[-0.03em] text-foreground sm:text-4xl lg:text-[2.75rem] lg:leading-[1.06]">
            One cockpit from preflight to flight review
          </h2>
          <p className="mt-4 max-w-xl text-base leading-relaxed text-muted-foreground sm:text-lg">
            Watch live aircraft over Baylands, check routes against stopping-margin geofences, clear 13 preflight gates, and export signed flight records from one browser app.
          </p>
        </div>

        <div
          role="tablist"
          aria-label="Command Center screens"
          onKeyDown={handleKeyDown}
          className="flex max-w-full shrink-0 items-center gap-1 overflow-x-auto border-b border-border pb-px lg:self-end"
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
                className={`relative cursor-pointer whitespace-nowrap px-3.5 py-2.5 font-mono text-xs font-medium tracking-wide transition-colors sm:px-4 ${
                  isActive
                    ? "text-foreground"
                    : "text-muted-foreground hover:text-foreground"
                }`}
              >
                <span className="mr-1.5 text-[10px] opacity-60">{screen.index}</span>
                <span>{screen.label}</span>
                {isActive && (
                  <span
                    aria-hidden="true"
                    className="absolute inset-x-0 -bottom-px h-0.5 bg-primary"
                  />
                )}
              </button>
            );
          })}
        </div>
      </div>

      <div
        role="tabpanel"
        id={`cc-panel-${current.id}`}
        aria-labelledby={`cc-tab-${current.id}`}
        className="mt-8 overflow-hidden rounded-xl border border-border bg-[#05070a] text-white shadow-[var(--frame-shadow)]"
      >
        <div className="flex items-center justify-between gap-4 border-b border-white/10 bg-[#080c12] px-4 py-3 sm:px-5">
          <div className="flex min-w-0 items-center gap-2.5">
            <span
              className={`h-2 w-2 shrink-0 rounded-full ${
                current.videoSrc
                  ? "bg-[#22d3ee] motion-safe:animate-pulse"
                  : "bg-white/40"
              }`}
              aria-hidden="true"
            />
            <span className="font-mono text-xs font-medium text-white">
              {current.videoSrc ? "Live Flight Recording" : "Command Center"}
            </span>
            <span className="truncate font-mono text-xs text-slate-400">
              {current.route}
            </span>
          </div>

          <div className="flex shrink-0 items-center gap-3">
            <span className="hidden font-mono text-[11px] tracking-wide text-slate-400 sm:inline">
              {current.videoSrc ? "2x · Gazebo Baylands · 3-drone SITL" : "Gazebo Baylands · 3-drone SITL"}
            </span>
            {current.videoSrc && (
              <button
                type="button"
                onClick={toggleVideo}
                aria-label={videoPaused ? "Play Command Center flight video" : "Pause Command Center flight video"}
                className="inline-flex h-7 cursor-pointer items-center gap-1.5 rounded-full border border-white/20 bg-white/8 px-3 font-mono text-[11px] text-white/85 transition-colors hover:border-white/35 hover:bg-white/15 hover:text-white"
              >
                {videoPaused ? (
                  <>
                    <Play className="h-3 w-3" aria-hidden="true" />
                    <span>Play</span>
                  </>
                ) : (
                  <>
                    <Pause className="h-3 w-3" aria-hidden="true" />
                    <span>Pause</span>
                  </>
                )}
              </button>
            )}
          </div>
        </div>

        <div className="relative aspect-video bg-[#05070a]">
          {current.videoSrc ? (
            <video
              key={current.id}
              ref={videoRef}
              autoPlay
              muted
              loop
              playsInline
              preload="auto"
              poster={`/images/command-center/${current.imageStem}.webp`}
              aria-label={current.alt}
              onPlay={() => setVideoPaused(false)}
              onPause={() => setVideoPaused(true)}
              className="block h-full w-full object-cover"
            >
              <source src={current.videoSrc} type="video/mp4" />
              <img
                src={`/images/command-center/${current.imageStem}.png`}
                alt={current.alt}
                width={1920}
                height={1080}
                className="block h-auto w-full"
              />
            </video>
          ) : (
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
                className="block h-full w-full object-cover"
              />
            </picture>
          )}
        </div>

        <div className="flex flex-col justify-between gap-4 border-t border-white/10 bg-[#080c12] px-5 py-4 sm:flex-row sm:items-center sm:px-6">
          <p className="max-w-3xl text-sm leading-relaxed text-slate-300">
            <strong className="font-display font-semibold text-white">
              {current.index} {current.label}
            </strong>{" "}
            — {current.summary}
          </p>
          <Link
            href={current.docHref}
            className="inline-flex shrink-0 items-center font-mono text-xs font-medium tracking-wide text-[#22d3ee] no-underline transition-colors hover:text-white"
          >
            {current.docLabel}
          </Link>
        </div>
      </div>
    </div>
  );
}
