"use client";

import React, { useEffect, useRef, useState } from "react";
import Link from "next/link";
import { Pause, Play } from "lucide-react";

const PILLARS = [
  {
    label: "Web Command Center",
    detail: "Plan missions, watch live video, and review flights in your browser.",
  },
  {
    label: "Onboard Safety",
    detail: "Geofences, preflight checks, and automatic return if the link drops.",
  },
  {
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
      className="relative flex min-h-[680px] w-full flex-col justify-between overflow-hidden bg-[#05070a] text-white lg:h-[100svh] lg:max-h-[900px]"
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
          className="absolute inset-0 bg-[#05070a]/55 lg:bg-transparent"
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
      </div>

      {/* Main editorial copy block */}
      <div className="relative z-10 mx-auto flex w-full max-w-6xl flex-1 items-center px-5 pt-22 pb-6 sm:px-6 sm:pt-24 lg:px-8">
        <div className="max-w-2xl">
          <h1 className="font-display text-[clamp(2.25rem,4.5vw,3.85rem)] font-bold leading-[1.02] tracking-[-0.03em] text-white">
            Run autonomous drone missions without starting from scratch
          </h1>

          <p className="mt-5 max-w-xl text-base leading-relaxed text-slate-200 sm:text-lg sm:leading-relaxed">
            Open-source mission software for PX4. Manage flights from a web Command Center, Python, or AI, with onboard safety you can test in simulation first.
          </p>

          <div className="mt-7 flex flex-wrap items-center gap-3.5">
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

      {/* Bottom capability bar + live video control (fits cleanly above the fold at 1280x800 and 1440x900) */}
      <div className="relative z-10 border-t border-white/12 bg-[#05070a]/78 backdrop-blur-md">
        <div className="mx-auto flex max-w-6xl flex-col gap-4 px-5 py-4 sm:px-6 lg:flex-row lg:items-center lg:justify-between lg:gap-8 lg:px-8">
          <div className="grid flex-1 gap-4 sm:grid-cols-3 sm:gap-6">
            {PILLARS.map((pillar) => (
              <div key={pillar.label} className="min-w-0">
                <div className="font-display text-sm font-semibold tracking-tight text-white">
                  {pillar.label}
                </div>
                <p className="mt-1 text-xs leading-relaxed text-slate-300">
                  {pillar.detail}
                </p>
              </div>
            ))}
          </div>

          <div className="flex shrink-0 items-center justify-between gap-3 border-t border-white/10 pt-3 lg:border-t-0 lg:pt-0">
            <span className="text-xs text-slate-400 lg:hidden">
              Live 3-drone simulation
            </span>
            <button
              type="button"
              onClick={togglePlayback}
              aria-label={paused ? "Play hero flight video" : "Pause hero flight video"}
              className="inline-flex h-9 cursor-pointer items-center gap-2 rounded-full border border-white/20 bg-white/8 px-3.5 text-xs font-medium text-white/85 transition-colors hover:border-white/35 hover:bg-white/15 hover:text-white"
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
