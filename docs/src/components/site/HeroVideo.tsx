"use client";

import { useEffect, useRef, useState } from "react";
import { Pause, Play } from "lucide-react";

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
    <figure className="mt-7 overflow-hidden rounded-2xl border border-border bg-card shadow-[var(--frame-shadow)] sm:mt-8">
      <div className="flex items-center justify-between gap-3 border-b border-border bg-muted/50 px-4 py-2.5">
        <div className="flex min-w-0 items-center gap-2">
          <span className="h-2.5 w-2.5 shrink-0 rounded-full bg-border" aria-hidden="true" />
          <span className="h-2.5 w-2.5 shrink-0 rounded-full bg-border" aria-hidden="true" />
          <span className="h-2.5 w-2.5 shrink-0 rounded-full bg-border" aria-hidden="true" />
          <span className="ml-2 truncate font-mono text-xs text-muted-foreground">
            DroneOS Command Center · Live Flight (/fly/drone1)
          </span>
        </div>
        <div className="flex shrink-0 items-center gap-3">
          <span className="hidden font-mono text-xs text-muted-foreground sm:inline">
            2x · Gazebo Baylands
          </span>
          <button
            type="button"
            onClick={togglePlayback}
            aria-label={paused ? "Play hero flight video" : "Pause hero flight video"}
            className="inline-flex cursor-pointer items-center gap-1.5 rounded-md border border-border bg-card px-2 py-1 font-mono text-xs text-muted-foreground transition-colors hover:bg-accent hover:text-foreground"
          >
            {paused ? (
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
        </div>
      </div>
      <div className="relative aspect-video bg-[#05070a]">
        <video
          ref={videoRef}
          autoPlay
          muted
          loop
          playsInline
          preload="auto"
          poster="/images/command-center/fly-live.webp"
          aria-label="DroneOS Command Center live flight video showing drone1 taking off, cruising across Baylands with onboard camera detection, and returning home"
          onPlay={() => setPaused(false)}
          onPause={() => setPaused(true)}
          className="block h-full w-full object-cover"
        >
          <source src="/videos/hero-flight.mp4" type="video/mp4" />
          <img
            src="/images/command-center/fly-live.png"
            alt="DroneOS Command Center live flight view over Baylands showing 3 drones, onboard front camera feed, Remote ID alert, and flight controls"
            width={1920}
            height={1080}
            className="block h-auto w-full"
          />
        </video>
      </div>
    </figure>
  );
}
