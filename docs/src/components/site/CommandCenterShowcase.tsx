"use client";

import React, { useEffect, useRef, useState } from "react";
import Link from "next/link";
import { Pause, Play } from "lucide-react";

interface ScreenSpec {
  id: string;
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
    label: "Fly",
    route: "/fly/drone1",
    imageStem: "fly-live",
    videoSrc: "/videos/hero-flight.mp4",
    alt: "DroneOS Command Center Fly screen showing live simulated flight video with front camera feed, object detection, satellite map, and flight controls",
    summary:
      "Watch the live map and onboard camera side by side, with object detection, safety alerts, and clear lost-link status. Only one operator or mission can control a drone at a time, and a hold-to-confirm Emergency Stop sits one click away.",
    docHref: "/docs/web-interface/command-center",
    docLabel: "Explore flight controls",
  },
  {
    id: "fleet",
    label: "Fleet",
    route: "/fleet",
    imageStem: "fleet-overview",
    alt: "DroneOS Command Center Fleet screen showing three drones on a live map, drone health inspector, and activity log",
    summary:
      "See all connected drones on one live map with battery, GPS, link, and boundary status. Click any drone to check its health or read the activity log without interrupting a flight in progress.",
    docHref: "/docs/web-interface/command-center",
    docLabel: "Command Center overview",
  },
  {
    id: "plan",
    label: "Plan",
    route: "/plan",
    imageStem: "plan-mission",
    alt: "DroneOS Command Center Plan screen configuring an autonomous Inspect mission inside a flight boundary",
    summary:
      "Build Patrol, Inspect, Search, Follow, and Dispatch missions right on the map. DroneOS checks your route against your flight boundaries and altitude limits before takeoff.",
    docHref: "/docs/architecture/plugins",
    docLabel: "How mission plugins work",
  },
  {
    id: "preflight",
    label: "Preflight",
    route: "/plan/preflight",
    imageStem: "preflight-checklist",
    alt: "DroneOS Command Center Preflight screen showing automated readiness checks for drone1",
    summary:
      "Catch missing boundaries, low battery reserves, or bad settings before the props spin. Automated preflight checks verify the drone is ready before launch unlocks.",
    docHref: "/docs/operations/preflight",
    docLabel: "Preflight checklist docs",
  },
  {
    id: "geofence",
    label: "Geofence",
    route: "/settings",
    imageStem: "settings-geofence",
    alt: "DroneOS Command Center Geofence screen editing a property flight boundary synced to three drones",
    summary:
      "Draw your flying area, altitude ceiling, and backup landing spots once on the map. DroneOS calculates safe braking room inside the boundary and confirms the fence is loaded onboard each drone.",
    docHref: "/docs/operations/bvlos-safety",
    docLabel: "Geofence and safety docs",
  },
  {
    id: "review",
    label: "Review",
    route: "/review",
    imageStem: "flight-review",
    alt: "DroneOS Command Center Review screen replaying a recorded flight with a timeline of events and flight record export",
    summary:
      "Replay the flight path alongside a timeline of commands, flight modes, and alerts. Export complete flight records and verification files in one click when you need to audit a mission.",
    docHref: "/docs/operations/bvlos-safety",
    docLabel: "Flight logs and exports",
  },
];

export default function CommandCenterShowcase() {
  const [activeIndex, setActiveIndex] = useState(0);
  const [videoPaused, setVideoPaused] = useState(false);
  const userPausedRef = useRef(false);
  const videoRef = useRef<HTMLVideoElement>(null);
  const current = SCREENS[activeIndex];

  const attemptAutoplay = () => {
    const video = videoRef.current;
    if (!video || !current.videoSrc || userPausedRef.current) return;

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
      playPromise
        .then(() => setVideoPaused(false))
        .catch(() => setVideoPaused(true));
    }
  };

  useEffect(() => {
    userPausedRef.current = false;
    attemptAutoplay();
  }, [current.id, current.videoSrc]);

  const toggleVideo = () => {
    const video = videoRef.current;
    if (!video) return;
    if (video.paused) {
      userPausedRef.current = false;
      video.play().then(
        () => setVideoPaused(false),
        () => setVideoPaused(true)
      );
    } else {
      userPausedRef.current = true;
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
      {/* Balanced two-column header: headline left, stakes summary right (no empty corner void) */}
      <div className="grid grid-cols-1 gap-6 lg:grid-cols-12 lg:items-end lg:gap-10">
        <div className="lg:col-span-6">
          <h2 className="font-display text-3xl font-bold tracking-[-0.03em] text-foreground sm:text-4xl lg:text-[2.6rem] lg:leading-[1.08]">
            Plan, monitor, and review missions in one Command Center
          </h2>
        </div>

        <div className="lg:col-span-6">
          <p className="text-base leading-relaxed text-muted-foreground sm:text-lg">
            A flight controller keeps a drone in the air, but real missions also need planning, preflight checks, geofences, lost-link safety, and flight records. DroneOS puts those tools in one browser app so your team does not have to build them from scratch.
          </p>
        </div>
      </div>

      {/* Full-width balanced tab bar right above the Command Center viewport */}
      <div className="mt-10 flex flex-col gap-3 border-b border-border sm:flex-row sm:items-center sm:justify-between">
        <div
          role="tablist"
          aria-label="Command Center screens"
          onKeyDown={handleKeyDown}
          className="flex items-center gap-1 overflow-x-auto pb-px"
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
                className={`relative cursor-pointer whitespace-nowrap px-4 py-3 text-sm font-medium transition-colors ${
                  isActive
                    ? "text-foreground"
                    : "text-muted-foreground hover:text-foreground"
                }`}
              >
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

        <span className="hidden text-xs text-muted-foreground sm:inline">
          {current.videoSrc
            ? "Live 3-drone simulation (2x speed)"
            : "3-drone simulation"}
        </span>
      </div>

      <div
        role="tabpanel"
        id={`cc-panel-${current.id}`}
        aria-labelledby={`cc-tab-${current.id}`}
        className="mt-6 overflow-hidden rounded-xl border border-border bg-[#05070a] text-white"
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
            <span className="text-xs font-medium text-white">
              {current.videoSrc ? "Live Flight Recording" : "Command Center"}
            </span>
            <span className="truncate font-mono text-xs text-slate-400">
              {current.route}
            </span>
          </div>

          {current.videoSrc && (
            <button
              type="button"
              onClick={toggleVideo}
              aria-label={
                videoPaused
                  ? "Play Command Center flight video"
                  : "Pause Command Center flight video"
              }
              className="inline-flex h-7 shrink-0 cursor-pointer items-center gap-1.5 rounded-full border border-white/20 bg-white/8 px-3 text-xs font-medium text-white/85 transition-colors hover:border-white/35 hover:bg-white/15 hover:text-white"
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
              onCanPlay={attemptAutoplay}
              onClick={toggleVideo}
              onPlay={() => setVideoPaused(false)}
              onPause={() => setVideoPaused(true)}
              className="block h-full w-full cursor-pointer object-cover"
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
              {current.label}:
            </strong>{" "}
            {current.summary}
          </p>
          <Link
            href={current.docHref}
            className="inline-flex shrink-0 items-center text-sm font-medium text-[#22d3ee] no-underline transition-colors hover:text-white"
          >
            {current.docLabel}
          </Link>
        </div>
      </div>
    </div>
  );
}
