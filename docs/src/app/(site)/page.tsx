import Link from "next/link";
import { ArrowRight, CheckCircle2, Cpu, Radio, ShieldCheck, Terminal } from "lucide-react";
import { Button } from "@/components/ui/button";
import { Container, Section } from "@/components/site/marketing";
import CommandCenterShowcase from "@/components/site/CommandCenterShowcase";
import CodeShowcase from "@/components/site/CodeShowcase";

const gatewayCapabilities = [
  {
    icon: ShieldCheck,
    title: "Single-pilot control locks",
    detail:
      "One pilot or job plugin commands an aircraft at a time. Viewers and map checks watch live telemetry without interrupting flight.",
  },
  {
    icon: Radio,
    title: "No ROS 2 on client machines",
    detail:
      "Browsers, Python scripts, and AI agents connect over HTTP and WebSockets (:8090). ROS 2 and Fast DDS stay on the aircraft side.",
  },
  {
    icon: Cpu,
    title: "Live job plugins",
    detail:
      "Add new mission types while the stack runs with droneos plugins install. If a plugin crashes or a pilot steps in, the aircraft holds or returns home.",
  },
  {
    icon: Terminal,
    title: "Full command audit log",
    detail:
      "Arm commands, waypoints, control handoffs, object detections, and signed preflight receipts log who triggered them and when.",
  },
];

const safetySpecs = [
  {
    title: "Lost-link return",
    locus: "Flight Controller",
    detail:
      "If ground heartbeats drop for 10 seconds, the aircraft holds for 5 seconds and returns home with zero exempt modes while the Fleet API blocks new plugin commands.",
  },
  {
    title: "Stopping-margin geofences",
    locus: "Autopilot + Companion",
    detail:
      "DroneOS insets your property boundary by JARUS SORA 2.5 GNSS, reaction, and braking margins, loads backup rally pads, and checks the onboard fence hash before takeoff.",
  },
  {
    title: "Onboard ADS-B avoidance",
    locus: "Companion",
    detail:
      "Tracks cooperative ADS-B traffic across pressure and ellipsoidal altitude datums and registers live arming checks so avoidance maneuvers run onboard during WAN drops.",
  },
  {
    title: "Landing-zone camera check",
    locus: "Companion",
    detail:
      "Before descending on return, the onboard camera scans Home and backup rally pads for people or vehicles, diverting to a clear pad or holding overhead.",
  },
  {
    title: "Gap-free FAA flight bundles",
    locus: "Companion + Fleet API",
    detail:
      "Spools 4 Hz telemetry onboard through link drops, pulls ULog files after disarm, backfills gaps on reconnect, and exports signed .bundle.zip archives with SHA256SUMS.txt.",
  },
];

const simSpecs = [
  "1-drone quick start and 3-drone Gazebo Harmonic Baylands worlds out of the box",
  "Stock PX4 v1.18.0 paired with ROS 2 Humble and Micro XRCE-DDS v2.4.2",
  "Live camera streams, CPU or Edge TPU object detection, polygon geofences, and traffic drills",
  "Patrol, Inspect, Search, Follow, and Dispatch plugins verified in CI",
];

const hardwareSpecs = [
  "Built for Holybro X500 V2 airframes with Pixhawk 6C on unmodified PX4 v1.18.0",
  "Containerized onboard stack for Raspberry Pi 5 or Jetson Orin Nano companion boards",
  "Localhost DDS discovery keeps flight control isolated from cellular and VPN jitter",
  "Same Fleet API, CLI, and Command Center over WireGuard, Tailscale, or LTE/5G (X500 field validation gates v0.1.0)",
];

export default function Home() {
  return (
    <div>
      {/* 1. Hero */}
      <Section className="border-b border-border pt-12 pb-16 sm:pt-16 sm:pb-20 lg:pt-20 lg:pb-24">
        <Container>
          <div className="max-w-3xl">
            <h1 className="text-4xl font-bold tracking-[-0.035em] text-foreground sm:text-5xl lg:text-[3.5rem] lg:leading-[1.08]">
              The open-source operating system for autonomous drone fleets
            </h1>
            <p className="mt-5 max-w-2xl text-lg leading-relaxed text-muted-foreground sm:text-xl">
              DroneOS brings fleet command, mission planning, geofences, and onboard BVLOS safety into one open-source stack. Fly from a browser, script missions in Python, or plug in your own autonomy on top of standard flight controllers.
            </p>

            <div className="mt-8 flex flex-wrap items-center gap-3.5">
              <Button asChild size="lg">
                <Link href="/docs/getting-started/quick-start">
                  <span>Start in Simulation</span>
                  <ArrowRight className="h-4 w-4" aria-hidden="true" />
                </Link>
              </Button>
              <Button asChild variant="outline" size="lg">
                <Link href="/docs/getting-started/overview">Read the Docs</Link>
              </Button>
            </div>
            <p className="mt-3.5 text-xs text-muted-foreground">
              Apache-2.0 open source. Runs on Ubuntu 22.04+ with no flight hardware needed.
            </p>
          </div>

          {/* 3-column horizontal proof bar */}
          <div className="mt-10 grid grid-cols-1 gap-px overflow-hidden rounded-xl border border-border bg-border sm:grid-cols-3">
            <div className="bg-card px-5 py-4">
              <div className="font-mono text-sm font-semibold text-foreground">
                6-screen Command Center
              </div>
              <p className="mt-1 text-sm text-muted-foreground">
                Fly, plan missions, manage geofences, and review flight logs in one web app.
              </p>
            </div>
            <div className="bg-card px-5 py-4">
              <div className="font-mono text-sm font-semibold text-foreground">
                13-check BVLOS launch gate
              </div>
              <p className="mt-1 text-sm text-muted-foreground">
                Blocks arming until parameters, fence hashes, and ADS-B checks pass.
              </p>
            </div>
            <div className="bg-card px-5 py-4">
              <div className="font-mono text-sm font-semibold text-foreground">
                Sim to flight line
              </div>
              <p className="mt-1 text-sm text-muted-foreground">
                Test multi-drone missions in Gazebo, then deploy the same stack to field airframes.
              </p>
            </div>
          </div>

          {/* Wide framed Baylands Command Center screenshot */}
          <figure className="mt-10 overflow-hidden rounded-2xl border border-border bg-card shadow-[var(--frame-shadow)]">
            <div className="flex items-center justify-between border-b border-border bg-muted/50 px-4 py-2.5">
              <div className="flex items-center gap-2">
                <span className="h-2.5 w-2.5 rounded-full bg-border" aria-hidden="true" />
                <span className="h-2.5 w-2.5 rounded-full bg-border" aria-hidden="true" />
                <span className="h-2.5 w-2.5 rounded-full bg-border" aria-hidden="true" />
                <span className="ml-2 font-mono text-xs text-muted-foreground">
                  DroneOS Command Center · Live Flight (/fly/drone1)
                </span>
              </div>
              <span className="hidden font-mono text-xs text-muted-foreground sm:inline">
                PX4 v1.18.0 · ROS 2 Humble
              </span>
            </div>
            <div className="bg-[#05070a]">
              <picture>
                <source
                  srcSet="/images/command-center/fly-live.webp"
                  type="image/webp"
                />
                <img
                  src="/images/command-center/fly-live.png"
                  alt="DroneOS Command Center live flight view over Baylands showing 3 drones, onboard front camera feed, Remote ID alert, and flight controls"
                  width={1920}
                  height={1080}
                  fetchPriority="high"
                  className="block h-auto w-full"
                />
              </picture>
            </div>
          </figure>
        </Container>
      </Section>

      {/* 2. Interactive 6-Screen Command Center Tour */}
      <Section surface="muted" className="border-b border-border">
        <Container>
          <CommandCenterShowcase />
        </Container>
      </Section>

      {/* 3. Unified Control Surface */}
      <Section className="border-b border-border">
        <Container>
          <div className="grid items-start gap-10 lg:grid-cols-[0.88fr_1.12fr] lg:gap-12">
            <div>
              <h2 className="text-3xl font-semibold tracking-tight text-foreground sm:text-4xl">
                Browser, Python, CLI, or AI agent through one gateway
              </h2>
              <p className="mt-4 text-base leading-relaxed text-muted-foreground sm:text-lg">
                Client machines skip raw ROS 2 topics and DDS setup. Operators, scripts, and mission plugins talk to the same authenticated Fleet API with shared control locks, geofence checks, and audit logs.
              </p>

              <div className="mt-8 flex flex-col gap-5">
                {gatewayCapabilities.map((item) => {
                  const Icon = item.icon;
                  return (
                    <div key={item.title} className="flex items-start gap-3.5">
                      <div className="mt-0.5 flex h-8 w-8 shrink-0 items-center justify-center rounded-lg border border-border bg-muted text-primary">
                        <Icon className="h-4 w-4" aria-hidden="true" />
                      </div>
                      <div>
                        <h3 className="text-sm font-semibold text-foreground">
                          {item.title}
                        </h3>
                        <p className="mt-1 text-sm leading-relaxed text-muted-foreground">
                          {item.detail}
                        </p>
                      </div>
                    </div>
                  );
                })}
              </div>

              <div className="mt-8 flex flex-wrap gap-5 text-sm font-medium">
                <Link
                  href="/docs/sdk-reference/droneos-cli"
                  className="inline-flex items-center gap-1.5 text-primary no-underline hover:underline"
                >
                  <span>CLI &amp; Python SDK Reference</span>
                  <ArrowRight className="h-4 w-4" aria-hidden="true" />
                </Link>
                <Link
                  href="/docs/sdk-reference/plugins"
                  className="inline-flex items-center gap-1.5 text-primary no-underline hover:underline"
                >
                  <span>Writing Job Plugins</span>
                  <ArrowRight className="h-4 w-4" aria-hidden="true" />
                </Link>
              </div>
            </div>

            <div className="min-w-0">
              <CodeShowcase />
            </div>
          </div>
        </Container>
      </Section>

      {/* 4. Onboard BVLOS Safety Architecture */}
      <Section surface="muted" className="border-b border-border">
        <Container>
          <div className="grid items-start gap-10 lg:grid-cols-[0.82fr_1.18fr] lg:gap-12">
            <div>
              <h2 className="text-3xl font-semibold tracking-tight text-foreground sm:text-4xl">
                Onboard safety holds if the ground link drops
              </h2>
              <p className="mt-4 text-base leading-relaxed text-muted-foreground sm:text-lg">
                Stabilization, geofence braking, and link-loss return run on the flight controller. Companion daemons keep logging telemetry, tracking ADS-B traffic, and checking landing pads through cellular or Wi-Fi outages.
              </p>

              <div className="mt-6 rounded-xl border border-border bg-card p-5">
                <div className="font-mono text-xs text-muted-foreground">
                  config/bvlos_release.json
                </div>
                <p className="mt-2 text-sm leading-relaxed text-foreground">
                  In BVLOS Mode, the Fleet API blocks arm, takeoff, and mission start (<code className="rounded bg-muted px-1.5 py-0.5 font-mono text-xs">HTTP 409</code>) until all 13 preflight checks and 33 pinned flight parameters pass. Each cleared flight writes an <code className="rounded bg-muted px-1.5 py-0.5 font-mono text-xs">HMAC-SHA256</code> launch receipt into the flight record.
                </p>
                <Link
                  href="/docs/operations/bvlos-safety"
                  className="mt-4 inline-flex items-center gap-1.5 text-sm font-medium text-primary no-underline hover:underline"
                >
                  <span>Read the BVLOS Safety specification</span>
                  <ArrowRight className="h-4 w-4" aria-hidden="true" />
                </Link>
              </div>
            </div>

            <div className="divide-y divide-border overflow-hidden rounded-2xl border border-border bg-card">
              {safetySpecs.map((spec) => (
                <div key={spec.title} className="p-5 sm:p-6">
                  <div className="flex flex-wrap items-center justify-between gap-2">
                    <h3 className="text-base font-semibold text-foreground">
                      {spec.title}
                    </h3>
                    <span className="rounded-md border border-border bg-muted px-2.5 py-0.5 font-mono text-xs text-muted-foreground">
                      {spec.locus}
                    </span>
                  </div>
                  <p className="mt-2 text-sm leading-relaxed text-muted-foreground">
                    {spec.detail}
                  </p>
                </div>
              ))}
            </div>
          </div>
        </Container>
      </Section>

      {/* 5. Simulation First, Built for Real Aircraft + Bottom CTA */}
      <Section>
        <Container>
          <div className="max-w-2xl">
            <h2 className="text-3xl font-semibold tracking-tight text-foreground sm:text-4xl">
              Test missions in simulation before spinning props
            </h2>
            <p className="mt-3 text-base leading-relaxed text-muted-foreground sm:text-lg">
              Run new plugins, geofence edges, and failsafe drills in 1-drone or 3-drone Gazebo Harmonic simulation, then deploy the same stack to real airframes.
            </p>
          </div>

          <div className="mt-10 grid gap-6 lg:grid-cols-2">
            <div className="flex flex-col justify-between rounded-2xl border border-border bg-card p-6 sm:p-8">
              <div>
                <div className="flex items-center justify-between gap-3">
                  <h3 className="text-xl font-semibold tracking-tight text-foreground">
                    Local Simulation
                  </h3>
                  <span className="rounded-full border border-emerald-500/30 bg-emerald-500/10 px-3 py-0.5 font-mono text-xs font-medium text-emerald-700 dark:text-emerald-400">
                    Verified in SITL
                  </span>
                </div>
                <p className="mt-2 text-sm leading-relaxed text-muted-foreground">
                  Fly a multi-drone fleet with live cameras, object detection, and ADS-B traffic on Ubuntu 22.04+ with no flight hardware.
                </p>
                <ul className="mt-6 flex flex-col gap-3 text-sm text-foreground">
                  {simSpecs.map((line) => (
                    <li key={line} className="flex items-start gap-2.5">
                      <CheckCircle2 className="mt-0.5 h-4 w-4 shrink-0 text-primary" aria-hidden="true" />
                      <span className="leading-relaxed">{line}</span>
                    </li>
                  ))}
                </ul>
              </div>
              <div className="mt-7 pt-5 border-t border-border">
                <Link
                  href="/docs/getting-started/quick-start"
                  className="inline-flex items-center gap-1.5 text-sm font-medium text-primary no-underline hover:underline"
                >
                  <span>Follow the Ubuntu 22.04+ SITL Quick Start</span>
                  <ArrowRight className="h-4 w-4" aria-hidden="true" />
                </Link>
              </div>
            </div>

            <div className="flex flex-col justify-between rounded-2xl border border-border bg-card p-6 sm:p-8">
              <div>
                <div className="flex items-center justify-between gap-3">
                  <h3 className="text-xl font-semibold tracking-tight text-foreground">
                    Field Hardware
                  </h3>
                  <span className="rounded-full border border-border bg-muted px-3 py-0.5 font-mono text-xs font-medium text-muted-foreground">
                    Holybro X500 V2
                  </span>
                </div>
                <p className="mt-2 text-sm leading-relaxed text-muted-foreground">
                  Move from laptop simulation to companion hardware without rewriting missions or API calls.
                </p>
                <ul className="mt-6 flex flex-col gap-3 text-sm text-foreground">
                  {hardwareSpecs.map((line) => (
                    <li key={line} className="flex items-start gap-2.5">
                      <CheckCircle2 className="mt-0.5 h-4 w-4 shrink-0 text-primary" aria-hidden="true" />
                      <span className="leading-relaxed">{line}</span>
                    </li>
                  ))}
                </ul>
              </div>
              <div className="mt-7 pt-5 border-t border-border">
                <Link
                  href="/docs/getting-started/pixhawk_drone_deployment"
                  className="inline-flex items-center gap-1.5 text-sm font-medium text-primary no-underline hover:underline"
                >
                  <span>Pixhawk &amp; companion deployment guide</span>
                  <ArrowRight className="h-4 w-4" aria-hidden="true" />
                </Link>
              </div>
            </div>
          </div>

          {/* Bottom CTA Bar */}
          <div className="mt-12 flex flex-col justify-between gap-6 rounded-2xl border border-border bg-muted/60 p-7 sm:p-9 lg:flex-row lg:items-center">
            <div className="max-w-xl">
              <h2 className="text-2xl font-semibold tracking-tight text-foreground">
                Launch your first simulated flight
              </h2>
              <p className="mt-2 text-sm leading-relaxed text-muted-foreground sm:text-base">
                Clone DroneOS, start the simulator, and command <code className="rounded bg-card px-1.5 py-0.5 font-mono text-xs text-foreground">drone1</code> from the CLI and Command Center on your workstation.
              </p>
            </div>

            <div className="flex flex-wrap items-center gap-3">
              <Button asChild size="lg">
                <Link href="/docs/getting-started/quick-start">Start in Simulation</Link>
              </Button>
              <Button asChild variant="outline" size="lg">
                <Link href="/docs/architecture/system-overview">Read the Architecture</Link>
              </Button>
              <Button asChild variant="ghost" size="lg">
                <a
                  href="https://github.com/ortegarod/drone-os"
                  target="_blank"
                  rel="noopener noreferrer"
                >
                  View on GitHub
                </a>
              </Button>
            </div>
          </div>
        </Container>
      </Section>
    </div>
  );
}
