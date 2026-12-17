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
      "Only one pilot or job plugin commands an aircraft at a time. Viewers and map checks can watch live telemetry without interrupting an active flight.",
  },
  {
    icon: Radio,
    title: "Client machines stay ROS-free",
    detail:
      "Web browsers, Python scripts, and AI agents connect over standard HTTP and WebSockets (:8090), leaving ROS 2 and Fast DDS isolated onboard.",
  },
  {
    icon: Cpu,
    title: "Drop-in autonomous job plugins",
    detail:
      "Add new mission types while the stack is running with droneos plugins install. If a plugin crashes or a pilot steps in, the aircraft holds or returns home safely.",
  },
  {
    icon: Terminal,
    title: "Complete operator audit trail",
    detail:
      "Every arm command, waypoint, control handoff, object sighting, and signed preflight receipt records who triggered it and when.",
  },
];

const safetySpecs = [
  {
    title: "Autonomous lost-link return",
    locus: "PX4 Autopilot",
    detail:
      "If ground heartbeats drop for 10 seconds, PX4 holds for 5 seconds and flies home autonomously with zero exempt modes while the Fleet API blocks new plugin commands.",
  },
  {
    title: "Stopping-margin geofences",
    locus: "PX4 + Companion",
    detail:
      "DroneOS insets your property boundary by JARUS SORA 2.5 GNSS, reaction, and braking margins, loads backup rally pads, and verifies the onboard fence hash before takeoff.",
  },
  {
    title: "Onboard ADS-B traffic avoidance",
    locus: "Companion",
    detail:
      "Tracks cooperative ADS-B traffic against pressure and ellipsoidal altitude datums and registers live PX4 arming checks so conflict maneuvers run onboard even across WAN outages.",
  },
  {
    title: "Camera landing-zone check",
    locus: "Companion",
    detail:
      "Before descending on return, the onboard camera scans Home and backup rally pads for people or vehicles, diverting to a clear pad or holding overhead until the spot is safe.",
  },
  {
    title: "Gap-free FAA flight bundles",
    locus: "Companion + Fleet API",
    detail:
      "Spools 4 Hz telemetry onboard through link drops, pulls PX4 .ulg logs after disarm, backfills gaps on reconnect, and exports signed .bundle.zip archives with SHA256SUMS.txt.",
  },
];

const simSpecs = [
  "1-drone quick start and 3-drone Gazebo Harmonic Baylands simulation out of the box",
  "Unmodified PX4 v1.18.0 paired with ROS 2 Humble and Micro XRCE-DDS v2.4.2",
  "Live camera streams, CPU or Edge TPU object detection, polygon geofences, and traffic drills",
  "All 5 bundled job plugins (Patrol, Inspect, Search, Follow, Dispatch) verified in CI",
];

const hardwareSpecs = [
  "Built for Holybro X500 V2 airframes with Pixhawk 6C running stock PX4 v1.18.0",
  "Containerized onboard stack for Raspberry Pi 5 or Jetson Orin Nano companion computers",
  "Localhost-only DDS discovery keeps flight control isolated from cellular and VPN jitter",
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
              Fly autonomous PX4 fleets without building the stack from scratch.
            </h1>
            <p className="mt-5 max-w-2xl text-lg leading-relaxed text-muted-foreground sm:text-xl">
              PX4 handles flight control, yet every team still ends up rebuilding fleet command, geofences, preflight gates, and flight logs on their own. DroneOS gives you the open-source Command Center, Fleet API, Python SDK, and onboard BVLOS safety stack on unmodified PX4 v1.18.0.
            </p>

            <div className="mt-8 flex flex-wrap items-center gap-3.5">
              <Button asChild size="lg">
                <Link href="/docs/getting-started/quick-start">
                  <span>Launch a Simulated Fleet</span>
                  <ArrowRight className="h-4 w-4" aria-hidden="true" />
                </Link>
              </Button>
              <Button asChild variant="outline" size="lg">
                <Link href="/docs/getting-started/overview">Explore the Docs</Link>
              </Button>
            </div>
            <p className="mt-3.5 text-xs text-muted-foreground">
              Apache-2.0 open source. Runs locally on Ubuntu 22.04+ with zero drone hardware required.
            </p>
          </div>

          {/* 3-column horizontal proof bar */}
          <div className="mt-10 grid grid-cols-1 gap-px overflow-hidden rounded-xl border border-border bg-border sm:grid-cols-3">
            <div className="bg-card px-5 py-4">
              <div className="font-mono text-sm font-semibold text-foreground">
                Zero PX4 firmware patches
              </div>
              <p className="mt-1 text-sm text-muted-foreground">
                Runs on stock PX4 v1.18.0 so upstream updates stay drop-in.
              </p>
            </div>
            <div className="bg-card px-5 py-4">
              <div className="font-mono text-sm font-semibold text-foreground">
                13-check BVLOS launch gate
              </div>
              <p className="mt-1 text-sm text-muted-foreground">
                Blocks arming until 33 PX4 params, fence hashes, and ADS-B checks pass.
              </p>
            </div>
            <div className="bg-card px-5 py-4">
              <div className="font-mono text-sm font-semibold text-foreground">
                One stack from SITL to X500
              </div>
              <p className="mt-1 text-sm text-muted-foreground">
                Prove missions on your laptop, then run the same containers on Pixhawk 6C.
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
                Fly from the browser, Python, CLI, or an AI agent through one gateway.
              </h2>
              <p className="mt-4 text-base leading-relaxed text-muted-foreground sm:text-lg">
                Skip raw ROS 2 topics and custom DDS glue on client machines. Every human operator, automation script, and job plugin talks to the same authenticated Fleet API with identical control locks, geofence checks, and audit trails.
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
                When the ground link drops, safety keeps running onboard.
              </h2>
              <p className="mt-4 text-base leading-relaxed text-muted-foreground sm:text-lg">
                Flight stabilization, geofence braking, and link-loss return live inside stock PX4. Companion-computer daemons keep recording flight data, tracking ADS-B traffic, and checking landing pads even if cellular or Wi-Fi goes dark.
              </p>

              <div className="mt-6 rounded-xl border border-border bg-card p-5">
                <div className="font-mono text-xs text-muted-foreground">
                  config/bvlos_release.json
                </div>
                <p className="mt-2 text-sm leading-relaxed text-foreground">
                  Turn on BVLOS Mode and the Fleet API rejects arm, takeoff, and mission start (<code className="rounded bg-muted px-1.5 py-0.5 font-mono text-xs">HTTP 409</code>) until all 13 preflight checks and 33 pinned PX4 parameters pass. Every cleared flight writes an <code className="rounded bg-muted px-1.5 py-0.5 font-mono text-xs">HMAC-SHA256</code> launch receipt directly into the flight log.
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
              Break missions in simulation before spinning real props.
            </h2>
            <p className="mt-3 text-base leading-relaxed text-muted-foreground sm:text-lg">
              Test new plugins, geofence edges, and failsafe drills in 1-drone or 3-drone Gazebo Harmonic SITL on your workstation, then run the exact same software on your airframe.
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
                  Fly a full multi-drone fleet with live cameras, object detection, and ADS-B traffic on Ubuntu 22.04+ with zero flight hardware.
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
                  Move from laptop simulation to companion hardware without rewriting a single mission or API call.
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
                Put a simulated drone in the air in minutes.
              </h2>
              <p className="mt-2 text-sm leading-relaxed text-muted-foreground sm:text-base">
                Clone the repository, start stock PX4 SITL, and command <code className="rounded bg-card px-1.5 py-0.5 font-mono text-xs text-foreground">drone1</code> from the CLI and Command Center on your own machine.
              </p>
            </div>

            <div className="flex flex-wrap items-center gap-3">
              <Button asChild size="lg">
                <Link href="/docs/getting-started/quick-start">Launch a Simulated Fleet</Link>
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
