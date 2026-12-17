"use client";

import React, { useEffect, useState } from "react";
import Link from "next/link";
import { usePathname } from "next/navigation";
import { useTheme } from "next-themes";
import { Menu, Moon, Sun, X } from "lucide-react";

export default function Navbar() {
  const pathname = usePathname();
  const [isOpen, setIsOpen] = useState(false);
  const [mounted, setMounted] = useState(false);
  const [scrolled, setScrolled] = useState(false);
  const { resolvedTheme, setTheme } = useTheme();

  useEffect(() => {
    setMounted(true);
    const onScroll = () => setScrolled(window.scrollY > 40);
    onScroll();
    window.addEventListener("scroll", onScroll, { passive: true });
    return () => window.removeEventListener("scroll", onScroll);
  }, []);

  const isDark = mounted ? resolvedTheme === "dark" : true;
  const isHome = pathname === "/";
  const overHero = isHome && !scrolled && !isOpen;

  const toggleTheme = () => {
    setTheme(isDark ? "light" : "dark");
  };

  return (
    <header
      className={`fixed inset-x-0 top-0 z-50 transition-all duration-300 ${
        overHero
          ? "border-b border-transparent bg-gradient-to-b from-[#05070a]/75 via-[#05070a]/30 to-transparent"
          : "border-b border-border bg-background/85 backdrop-blur-md supports-[backdrop-filter]:bg-background/75"
      }`}
    >
      <div className="mx-auto max-w-6xl px-5 sm:px-6 lg:px-8">
        <div className="flex h-16 items-center justify-between gap-4">
          <Link
            href="/"
            className={`inline-flex items-center gap-2.5 no-underline transition-opacity hover:opacity-90 ${
              overHero ? "text-white" : "text-foreground"
            }`}
            aria-label="DroneOS home"
          >
            <img
              src="/brand/droneos-mark.svg"
              alt=""
              width="30"
              height="30"
              className="h-[30px] w-[30px] shrink-0 rounded-[7px]"
            />
            <span
              className={`font-display text-lg font-bold tracking-tight ${
                overHero ? "text-white" : "text-foreground"
              }`}
            >
              Drone<span className={overHero ? "text-[#22d3ee]" : "text-primary"}>OS</span>
            </span>
          </Link>

          <nav className="hidden items-center gap-3 md:flex" aria-label="Main navigation">
            <Link
              href="/docs/getting-started/overview"
              className={`rounded-lg px-3 py-2 text-sm font-medium no-underline transition-colors ${
                overHero
                  ? "text-white/80 hover:bg-white/10 hover:text-white"
                  : "text-muted-foreground hover:bg-accent hover:text-foreground"
              }`}
            >
              Docs
            </Link>

            <button
              type="button"
              onClick={toggleTheme}
              className={`inline-flex h-9 w-9 cursor-pointer items-center justify-center rounded-lg border transition-colors ${
                overHero
                  ? "border-white/20 bg-white/8 text-white/80 backdrop-blur-md hover:bg-white/15 hover:text-white"
                  : "border-border bg-card text-muted-foreground hover:bg-accent hover:text-foreground"
              }`}
              aria-label={isDark ? "Switch to light mode" : "Switch to dark mode"}
              title={isDark ? "Switch to light mode" : "Switch to dark mode"}
            >
              {mounted && isDark ? (
                <Sun className="h-4 w-4" aria-hidden="true" />
              ) : (
                <Moon className="h-4 w-4" aria-hidden="true" />
              )}
            </button>

            <a
              href="https://github.com/ortegarod/drone-os"
              className={`inline-flex h-9 items-center gap-2 rounded-full border px-4 text-sm font-medium no-underline transition-colors ${
                overHero
                  ? "border-white/20 bg-white/8 text-white backdrop-blur-md hover:border-white/35 hover:bg-white/15"
                  : "border-border bg-card text-foreground hover:bg-accent"
              }`}
              target="_blank"
              rel="noopener noreferrer"
              aria-label="GitHub repository"
            >
              <svg viewBox="0 0 16 16" width="16" height="16" aria-hidden="true" className="shrink-0">
                <path
                  fill="currentColor"
                  d="M8 0C3.58 0 0 3.58 0 8c0 3.54 2.29 6.53 5.47 7.59.4.07.55-.17.55-.38 0-.19-.01-.82-.01-1.49-2.01.37-2.53-.49-2.69-.94-.09-.23-.48-.94-.82-1.13-.28-.15-.68-.52-.01-.53.63-.01 1.08.58 1.23.82.72 1.21 1.87.87 2.33.66.07-.52.28-.87.51-1.07-1.78-.2-3.64-.89-3.64-3.95 0-.87.31-1.59.82-2.15-.08-.2-.36-1.02.08-2.12 0 0 .67-.21 2.2.82.64-.18 1.32-.27 2-.27s1.36.09 2 .27c1.53-1.04 2.2-.82 2.2-.82.44 1.1.16 1.92.08 2.12.51.56.82 1.27.82 2.15 0 3.07-1.87 3.75-3.65 3.95.29.25.54.73.54 1.48 0 1.07-.01 1.93-.01 2.2 0 .21.15.46.55.38A8.013 8.013 0 0 0 16 8c0-4.42-3.58-8-8-8z"
                />
              </svg>
              <span>GitHub</span>
            </a>

            <Link
              href="/docs/getting-started/quick-start"
              className={`inline-flex h-9 items-center justify-center rounded-full px-4 text-sm font-semibold no-underline transition-colors ${
                overHero
                  ? "bg-white text-[#05070a] hover:bg-slate-200"
                  : "bg-primary text-primary-foreground hover:opacity-90"
              }`}
            >
              Start in Simulation
            </Link>
          </nav>

          <div className="flex items-center gap-2 md:hidden">
            <button
              type="button"
              onClick={toggleTheme}
              className={`inline-flex h-9 w-9 cursor-pointer items-center justify-center rounded-lg border transition-colors ${
                overHero
                  ? "border-white/20 bg-white/8 text-white/85 backdrop-blur-md hover:bg-white/15 hover:text-white"
                  : "border-border bg-card text-muted-foreground hover:bg-accent hover:text-foreground"
              }`}
              aria-label={isDark ? "Switch to light mode" : "Switch to dark mode"}
            >
              {mounted && isDark ? (
                <Sun className="h-4 w-4" aria-hidden="true" />
              ) : (
                <Moon className="h-4 w-4" aria-hidden="true" />
              )}
            </button>

            <button
              onClick={() => setIsOpen(!isOpen)}
              type="button"
              className={`inline-flex h-9 w-9 cursor-pointer items-center justify-center rounded-lg border transition-colors ${
                overHero
                  ? "border-white/20 bg-white/8 text-white backdrop-blur-md hover:bg-white/15"
                  : "border-border bg-card text-foreground hover:bg-accent"
              }`}
              aria-controls="mobile-menu"
              aria-expanded={isOpen}
              aria-label={isOpen ? "Close menu" : "Open menu"}
            >
              {isOpen ? <X className="h-4 w-4" /> : <Menu className="h-4 w-4" />}
            </button>
          </div>
        </div>
      </div>

      {isOpen && (
        <div className="border-t border-border bg-background px-5 py-4 shadow-lg md:hidden" id="mobile-menu">
          <div className="flex flex-col gap-1.5">
            <Link
              href="/docs/getting-started/overview"
              onClick={() => setIsOpen(false)}
              className="block rounded-lg px-3 py-2.5 text-sm font-medium text-foreground no-underline transition-colors hover:bg-accent"
            >
              Docs
            </Link>
            <a
              href="https://github.com/ortegarod/drone-os"
              className="flex items-center gap-2 rounded-lg px-3 py-2.5 text-sm font-medium text-foreground no-underline transition-colors hover:bg-accent"
              target="_blank"
              rel="noopener noreferrer"
            >
              <svg viewBox="0 0 16 16" width="16" height="16" aria-hidden="true" className="shrink-0">
                <path
                  fill="currentColor"
                  d="M8 0C3.58 0 0 3.58 0 8c0 3.54 2.29 6.53 5.47 7.59.4.07.55-.17.55-.38 0-.19-.01-.82-.01-1.49-2.01.37-2.53-.49-2.69-.94-.09-.23-.48-.94-.82-1.13-.28-.15-.68-.52-.01-.53.63-.01 1.08.58 1.23.82.72 1.21 1.87.87 2.33.66.07-.52.28-.87.51-1.07-1.78-.2-3.64-.89-3.64-3.95 0-.87.31-1.59.82-2.15-.08-.2-.36-1.02.08-2.12 0 0 .67-.21 2.2.82.64-.18 1.32-.27 2-.27s1.36.09 2 .27c1.53-1.04 2.2-.82 2.2-.82.44 1.1.16 1.92.08 2.12.51.56.82 1.27.82 2.15 0 3.07-1.87 3.75-3.65 3.95.29.25.54.73.54 1.48 0 1.07-.01 1.93-.01 2.2 0 .21.15.46.55.38A8.013 8.013 0 0 0 16 8c0-4.42-3.58-8-8-8z"
                />
              </svg>
              <span>GitHub</span>
            </a>
            <Link
              href="/docs/getting-started/quick-start"
              onClick={() => setIsOpen(false)}
              className="mt-2 inline-flex h-10 items-center justify-center rounded-full bg-primary px-4 text-sm font-semibold text-primary-foreground no-underline transition-opacity hover:opacity-90"
            >
              Start in Simulation
            </Link>
          </div>
        </div>
      )}
    </header>
  );
}
