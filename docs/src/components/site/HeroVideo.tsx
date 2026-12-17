"use client";

import { useEffect, useRef, useState } from "react";
import Link from "next/link";
import { Pause, Play } from "lucide-react";

const heroPillars = [
  {
    index: "01",
    title: "Command Center",
    detail: "Browser flight deck, mission planner, and signed FAA log replay",
  },
  {
    index: "02",
    title: "13-Check BVLOS Gate",
    detail: "Onboard geofences, ADS-B avoidance, and HMAC launch receipts",
  },
  {
    index: "03",
    title: "Sim to Airframe",
    detail: "Same stack from multi-drone Gazebo Baylands to field X500 hardware",
  },
];

export default function HeroVideo() {
  const videoRef = useRef<HTMLVideoElement>(null);
  const [paused, setPaused] = useState(false);

  useEffect(() => {
    const video = videoRef.current;
    if (!video) return;

    video.muted = true;
    video.defaultMuted = true;

    const prefersReducedMotion = window.matchMedia(
      "(prefers-reduced-motion: reduce)"
    ).matches;

    if (prefersReducedMotion) {
      video.pause();
      setPaused(true);
      return;
    }

    const playPromise = video.play();
    if (playPromise && typeof playPromise.catch === "function") {
      playPromise.catch(() => {
        setPaused(true);
      });
    }
  }, []);

  const togglePlayback = () => {
    const video = videoRef.current;
    if (!video) return;
    if (video.paused) {
      video.play().then(
        () => setPaused(false),
        () => setPaused(true)
      );
    } else {
      video.pause();
      setPaused(true);
    }
  };

  return (
    <section
      aria-label="DroneOS overview"
      className="relative -mt-16 flex min-h-[680px] w-full flex-col justify-between overflow-hidden border-b border-white/10 bg-[#05070a] text-white sm:min-h-[740px] lg:h-[100svh] lg:min-h-[760px] lg:max-h-[960px]"
    >
      {/* Full-bleed live Baylands flight canvas */}
      <div className="pointer-events-none absolute inset-0 overflow-hidden bg-[#05070a]">
        <video
          ref={videoRef}
          autoPlay
          muted
          loop
          playsInline
          preload="auto"
          poster="/images/command-center/fly-live.webp"
          aria-label="DroneOS Command Center live flight over Baylands showing three autonomous drones, onboard camera feed, and geofence boundary"
          onPlay={() => setPaused(false)}
          onPause={() => setPaused(true)}
          className="h-full w-full scale-[1.09] object-cover object-[58%_44%] brightness-[0.82] contrast-[1.06] saturate-[1.08]"
        >
          <source src="/videos/hero-flight.mp4" type="video/mp4" />
        </video>

        {/* Mobile readability veil */}
        <div
          aria-hidden="true"
          className="absolute inset-0 bg-[#05070a]/50 lg:bg-transparent"
        />

        {/* Asymmetric cinema scrims: deep editorial dark on left/top/bottom, clearer live flight view on right */}
        <div
          aria-hidden="true"
          className="absolute inset-0"
          style={{
            background:
              "linear-gradient(95deg, rgba(5,7,10,0.95) 0%, rgba(5,7,10,0.84) 30%, rgba(5,7,10,0.32) 54%, rgba(5,7,10,0.12) 84%, rgba(5,7,10,0.62) 100%)",
          }}
        />
        <div
          aria-hidden="true"
          className="absolute inset-0"
          style={{
            background:
              "linear-gradient(180deg, rgba(5,7,10,0.92) 0%, rgba(5,7,10,0.42) 18%, rgba(5,7,10,0.08) 52%, rgba(5,7,10,0.96) 94%, #05070a 100%)",
          }}
        />
        {/* Subtle flight-deck reference grid */}
        <div
          aria-hidden="true"
          className="absolute inset-0 opacity-[0.045]"
          style={{
            backgroundImage:
              "linear-gradient(to right, rgba(255,255,255,0.6) 1px, transparent 1px), linear-gradient(to bottom, rgba(255,255,255,0.6) 1px, transparent 1px)",
            backgroundSize: "72px 72px",
          }}
        />
      </div>

      {/* Main editorial lockup */}
      <div className="relative z-10 mx-auto flex w-full max-w-6xl flex-1 flex-col justify-end px-5 pt-28 pb-12 sm:px-6 sm:pt-36 sm:pb-16 lg:px-8 lg:pb-20">
        <div className="max-w-2xl">
          <div className="inline-flex items-center gap-2.5 font-mono text-[11px] font-medium tracking-[0.2em] text-white/70 uppercase">
            <span
              className="h-1.5 w-1.5 rounded-full bg-[#22d3ee] motion-safe:animate-pulse"
              aria-hidden="true"
            />
            <span>Open-Source Fleet OS</span>
          </div>

          <h1 className="font-display mt-5 text-[2.6rem] leading-[1.01] font-bold tracking-[-0.035em] text-white sm:text-6xl lg:text-[4.5rem] lg:leading-[0.97]">
            The operating system for autonomous fleets
          </h1>

          <p className="mt-5 max-w-[34rem] text-base leading-relaxed text-slate-300 sm:text-lg">
            DroneOS unifies fleet command, mission planning, geofences, and onboard BVLOS safety. Fly from a browser, script missions in Python, and deploy from simulation to field airframes.
          </p>

          <div className="mt-8 flex flex-wrap items-center gap-3.5">
            <Link
              href="/docs/getting-started/quick-start"
              className="inline-flex h-12 items-center justify-center rounded-full bg-white px-7 text-sm font-semibold text-[#05070a] no-underline transition-colors hover:bg-slate-200"
            >
              Start in Simulation
            </Link>
            <Link
              href="/docs/getting-started/overview"
              className="inline-flex h-12 items-center justify-center rounded-full border border-white/25 bg-white/8 px-7 text-sm font-medium text-white no-underline backdrop-blur-md transition-colors hover:border-white/45 hover:bg-white/16"
            >
              Read the Docs
            </Link>
          </div>
        </div>
      </div>

      {/* Bottom architectural capability rail */}
      <div className="relative z-10 border-t border-white/12 bg-[#05070a]/72 backdrop-blur-md">
        <div className="mx-auto flex max-w-6xl flex-col gap-5 px-5 py-5 sm:px-6 lg:flex-row lg:items-center lg:justify-between lg:gap-8 lg:px-8">
          <div className="grid flex-1 grid-cols-1 gap-4 sm:grid-cols-3 sm:gap-6 lg:divide-x lg:divide-white/12">
            {heroPillars.map((item, idx) => (
              <div
                key={item.index}
                className={idx > 0 ? "lg:pl-6" : ""}
              >
                <div className="flex items-baseline gap-2.5">
                  <span className="font-mono text-[11px] font-medium text-[#22d3ee]">
                    {item.index}
                  </span>
                  <span className="font-display text-sm font-semibold tracking-tight text-white">
                    {item.title}
                  </span>
                </div>
                <p className="mt-1 text-xs leading-relaxed text-slate-400">
                  {item.detail}
                </p>
              </div>
            ))}
          </div>

          <div className="flex shrink-0 items-center justify-between gap-3 border-t border-white/10 pt-3 lg:border-t-0 lg:pt-0">
            <a
              href="#command-center"
              className="font-mono text-[11px] tracking-wide text-slate-300 no-underline transition-colors hover:text-white"
            >
              Watch full flight
            </a>
            <button
              type="button"
              onClick={togglePlayback}
              aria-label={paused ? "Play hero flight video" : "Pause hero flight video"}
              className="inline-flex h-9 cursor-pointer items-center gap-2 rounded-full border border-white/20 bg-white/8 px-3.5 font-mono text-xs text-white/85 transition-colors hover:border-white/35 hover:bg-white/15 hover:text-white"
            >
              {paused ? (
                <>
                  <Play className="h-3.5 w-3.5" aria-hidden="true" />
                  <span>Play</span>
                </>
              ) : (
                <>
                  <Pause className="h-3.5 w-3.5" aria-hidden="true" />
                  <span>Pause</span>
                </>
              )}
            </button>
          </div>
        </div>
      </div>
    </section>
  );
}
