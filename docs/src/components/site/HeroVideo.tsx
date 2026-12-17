"use client";

import React, { useEffect, useRef, useState } from "react";
import Link from "next/link";
import { Pause, Play } from "lucide-react";

const PILLARS = [
  {
    index: "01",
    label: "Web Command Center",
    detail: "Plan missions, watch live video, and review flights in your browser.",
  },
  {
    index: "02",
    label: "Onboard Safety",
    detail: "Geofences, preflight checks, and automatic return if the link drops.",
  },
  {
    index: "03",
    label: "Sim to Real Drone",
    detail: "Test on Linux with no drone needed, then run the same software on PX4 hardware.",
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
      className="relative flex min-h-[100svh] w-full flex-col justify-between overflow-hidden bg-[#05070a] text-white"
    >
      {/* Full-bleed live simulation backdrop */}
      <div className="pointer-events-none absolute inset-0 overflow-hidden">
        <video
          ref={videoRef}
          autoPlay
          muted
          loop
          playsInline
          preload="auto"
          poster="/images/command-center/fly-live.webp"
          aria-label="DroneOS Command Center live simulated flight showing three autonomous drones, onboard camera view, and flight boundary"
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
              "linear-gradient(180deg, rgba(5,7,10,0.84) 0%, rgba(5,7,10,0.12) 24%, rgba(5,7,10,0.16) 66%, rgba(5,7,10,0.96) 100%)",
          }}
        />

        {/* Subtle aerospace grid texture */}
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

      {/* Main editorial copy block */}
      <div className="relative z-10 mx-auto flex w-full max-w-6xl flex-1 items-center px-5 pt-24 pb-8 sm:px-6 sm:pt-28 lg:px-8">
        <div className="max-w-2xl">
          <div className="inline-flex items-center gap-2.5 font-mono text-[11px] font-medium tracking-[0.2em] text-[#22d3ee] uppercase">
            <span className="h-1.5 w-1.5 rounded-full bg-[#22d3ee] motion-safe:animate-pulse" aria-hidden="true" />
            <span>Open-source mission software for PX4</span>
          </div>

          <h1 className="font-display mt-5 text-[clamp(2.25rem,4.6vw,3.95rem)] font-bold leading-[1.01] tracking-[-0.035em] text-white">
            Run autonomous drone missions without starting from scratch
          </h1>

          <p className="mt-5 max-w-xl text-base leading-relaxed text-slate-300 sm:text-lg sm:leading-relaxed">
            Manage flights from a web Command Center, Python, or AI, with onboard safety you can test in simulation first.
          </p>

          <div className="mt-8 flex flex-wrap items-center gap-3.5">
            <Link
              href="/docs/getting-started/quick-start"
              className="inline-flex h-12 items-center justify-center rounded-full bg-white px-7 text-sm font-semibold text-[#05070a] no-underline transition-colors hover:bg-slate-200"
            >
              Start in Simulation
            </Link>
            <a
              href="#command-center"
              className="inline-flex h-12 items-center justify-center rounded-full border border-white/25 bg-white/8 px-7 text-sm font-medium text-white no-underline backdrop-blur-md transition-colors hover:border-white/45 hover:bg-white/16"
            >
              Watch Live Flight
            </a>
          </div>
        </div>
      </div>

      {/* Bottom architectural capability rail + live video control */}
      <div className="relative z-10 border-t border-white/12 bg-[#05070a]/72 backdrop-blur-md">
        <div className="mx-auto flex max-w-6xl flex-col gap-5 px-5 py-5 sm:px-6 lg:flex-row lg:items-center lg:justify-between lg:gap-8 lg:px-8">
          <div className="grid flex-1 gap-4 sm:grid-cols-3 sm:gap-6">
            {PILLARS.map((pillar) => (
              <div key={pillar.index} className="min-w-0">
                <div className="flex items-center gap-2 font-mono text-[11px] tracking-[0.14em] text-[#22d3ee] uppercase">
                  <span>{pillar.index}</span>
                  <span className="text-white/90">{pillar.label}</span>
                </div>
                <p className="mt-1 text-xs leading-relaxed text-slate-400">
                  {pillar.detail}
                </p>
              </div>
            ))}
          </div>

          <div className="flex shrink-0 items-center justify-between gap-3 border-t border-white/10 pt-3 lg:border-t-0 lg:pt-0">
            <span className="font-mono text-[11px] tracking-wide text-slate-400 lg:hidden">
              Live 3-drone simulation
            </span>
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
