import Link from "next/link";
import { Container, Section } from "@/components/site/marketing";
import CommandCenterShowcase from "@/components/site/CommandCenterShowcase";
import CodeShowcase from "@/components/site/CodeShowcase";
import HeroVideo from "@/components/site/HeroVideo";

const gatewayCapabilities = [
  {
    index: "01",
    title: "Single-pilot control locks",
    detail:
      "One pilot or job plugin commands an aircraft at a time. Viewers and map checks watch live telemetry without interrupting flight.",
  },
  {
    index: "02",
    title: "Zero ROS 2 on client machines",
    detail:
      "Browsers, Python scripts, and AI agents connect over HTTP and WebSockets (:8090). ROS 2 and Fast DDS stay isolated on the aircraft side.",
  },
  {
    index: "03",
    title: "Hot-installable job plugins",
    detail:
      "Add new mission types while the stack runs with droneos plugins install. If a plugin crashes or a pilot steps in, the aircraft holds or returns home.",
  },
  {
    index: "04",
    title: "Full command audit log",
    detail:
      "Arm commands, waypoints, control handoffs, object detections, and signed preflight receipts log who triggered them and when.",
  },
];

const safetyMetrics = [
  { value: "13", label: "Preflight gates" },
  { value: "33", label: "Pinned parameters" },
  { value: "4 Hz", label: "Onboard spool" },
];

const safetySpecs = [
  {
    index: "01",
    title: "Lost-link return",
    locus: "Flight Controller",
    detail:
      "If ground heartbeats drop for 10 seconds, the aircraft holds for 5 seconds and returns home with zero exempt modes while the Fleet API blocks new plugin commands.",
  },
  {
    index: "02",
    title: "Stopping-margin geofences",
    locus: "Autopilot + Companion",
    detail:
      "DroneOS insets your property boundary by JARUS SORA 2.5 GNSS, reaction, and braking margins, loads backup rally pads, and verifies the onboard fence hash before takeoff.",
  },
  {
    index: "03",
    title: "Onboard ADS-B avoidance",
    locus: "Companion",
    detail:
      "Tracks cooperative ADS-B traffic across pressure and ellipsoidal altitude datums and registers live arming checks so avoidance maneuvers run onboard during WAN drops.",
  },
  {
    index: "04",
    title: "Landing-zone camera check",
    locus: "Companion",
    detail:
      "Before descending on return, the onboard camera scans Home and backup rally pads for people or vehicles, diverting to a clear pad or holding overhead.",
  },
  {
    index: "05",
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
      {/* 1. Full-Bleed Aerospace Hero */}
      <HeroVideo />

      {/* 2. Live Flight & 6-Screen Command Center Tour */}
      <Section className="border-b border-border">
        <Container>
          <CommandCenterShowcase />
        </Container>
      </Section>

      {/* 3. Unified Control Surface */}
      <Section surface="muted" className="border-b border-border">
        <Container>
          <div className="grid items-start gap-12 lg:grid-cols-[0.86fr_1.14fr] lg:gap-14">
            <div>
              <div className="font-mono text-[11px] font-medium tracking-[0.2em] text-primary uppercase">
                02 / Control Surface
              </div>
              <h2 className="font-display mt-3 text-3xl font-bold tracking-[-0.03em] text-foreground sm:text-4xl lg:leading-[1.08]">
                Browser, Python, CLI, or agent through one gateway
              </h2>
              <p className="mt-4 text-base leading-relaxed text-muted-foreground sm:text-lg">
                Client machines skip raw ROS 2 topics and DDS setup. Operators, scripts, and mission plugins talk to the same authenticated Fleet API with shared control locks, geofence checks, and audit logs.
              </p>

              <div className="mt-8 divide-y divide-border border-y border-border">
                {gatewayCapabilities.map((item) => (
                  <div key={item.index} className="grid grid-cols-[2rem_1fr] gap-3 py-4">
                    <span className="font-mono text-xs font-medium text-primary pt-0.5">
                      {item.index}
                    </span>
                    <div>
                      <h3 className="font-display text-sm font-semibold tracking-tight text-foreground">
                        {item.title}
                      </h3>
                      <p className="mt-1 text-sm leading-relaxed text-muted-foreground">
                        {item.detail}
                      </p>
                    </div>
                  </div>
                ))}
              </div>

              <div className="mt-7 flex flex-wrap gap-6 font-mono text-xs font-medium tracking-wide">
                <Link
                  href="/docs/sdk-reference/droneos-cli"
                  className="text-primary no-underline transition-colors hover:text-foreground"
                >
                  CLI &amp; Python SDK Reference
                </Link>
                <Link
                  href="/docs/sdk-reference/plugins"
                  className="text-primary no-underline transition-colors hover:text-foreground"
                >
                  Writing Job Plugins
                </Link>
              </div>
            </div>

            <div className="min-w-0 lg:pt-8">
              <CodeShowcase />
            </div>
          </div>
        </Container>
      </Section>

      {/* 4. Onboard BVLOS Safety Architecture */}
      <Section className="border-b border-border">
        <Container>
          <div className="grid items-start gap-12 lg:grid-cols-[0.82fr_1.18fr] lg:gap-14">
            <div>
              <div className="font-mono text-[11px] font-medium tracking-[0.2em] text-primary uppercase">
                03 / Onboard Safety
              </div>
              <h2 className="font-display mt-3 text-3xl font-bold tracking-[-0.03em] text-foreground sm:text-4xl lg:leading-[1.08]">
                Onboard safety holds if the ground link drops
              </h2>
              <p className="mt-4 text-base leading-relaxed text-muted-foreground sm:text-lg">
                Stabilization, geofence braking, and link-loss return run on the flight controller. Companion daemons keep logging telemetry, tracking ADS-B traffic, and checking landing pads through cellular or Wi-Fi outages.
              </p>

              {/* Key quantitative telemetry strip */}
              <div className="mt-8 grid grid-cols-3 divide-x divide-border border-y border-border py-4">
                {safetyMetrics.map((metric, idx) => (
                  <div key={metric.label} className={idx > 0 ? "pl-4 sm:pl-5" : ""}>
                    <div className="font-display text-2xl font-bold tracking-tight text-foreground tabular-nums sm:text-3xl">
                      {metric.value}
                    </div>
                    <div className="mt-1 font-mono text-[11px] tracking-wide text-muted-foreground uppercase">
                      {metric.label}
                    </div>
                  </div>
                ))}
              </div>

              {/* Editorial callout with precision left rule */}
              <div className="mt-8 border-l-2 border-primary pl-5">
                <div className="font-mono text-xs text-muted-foreground">
                  config/bvlos_release.json
                </div>
                <p className="mt-2 text-sm leading-relaxed text-foreground">
                  In BVLOS Mode, the Fleet API blocks arm, takeoff, and mission start (
                  <code className="rounded bg-muted px-1.5 py-0.5 font-mono text-xs">
                    HTTP 409
                  </code>
                  ) until all 13 preflight checks and 33 pinned flight parameters pass. Each cleared flight writes an{" "}
                  <code className="rounded bg-muted px-1.5 py-0.5 font-mono text-xs">
                    HMAC-SHA256
                  </code>{" "}
                  launch receipt into the flight record.
                </p>
                <Link
                  href="/docs/operations/bvlos-safety"
                  className="mt-4 inline-block font-mono text-xs font-medium tracking-wide text-primary no-underline transition-colors hover:text-foreground"
                >
                  Read the BVLOS Safety specification
                </Link>
              </div>
            </div>

            <div className="divide-y divide-border border-y border-border">
              {safetySpecs.map((spec) => (
                <div key={spec.index} className="grid grid-cols-[2rem_1fr] gap-3 py-5 sm:gap-4 sm:py-6">
                  <span className="font-mono text-xs font-medium text-primary pt-1">
                    {spec.index}
                  </span>
                  <div>
                    <div className="flex flex-wrap items-baseline justify-between gap-2">
                      <h3 className="font-display text-base font-semibold tracking-tight text-foreground sm:text-lg">
                        {spec.title}
                      </h3>
                      <span className="font-mono text-[11px] tracking-wider text-muted-foreground uppercase">
                        {spec.locus}
                      </span>
                    </div>
                    <p className="mt-2 text-sm leading-relaxed text-muted-foreground">
                      {spec.detail}
                    </p>
                  </div>
                </div>
              ))}
            </div>
          </div>
        </Container>
      </Section>

      {/* 5. Simulation to Field Airframe */}
      <Section surface="muted" className="border-b border-border">
        <Container>
          <div className="max-w-2xl">
            <div className="font-mono text-[11px] font-medium tracking-[0.2em] text-primary uppercase">
              04 / Deployment
            </div>
            <h2 className="font-display mt-3 text-3xl font-bold tracking-[-0.03em] text-foreground sm:text-4xl lg:text-[2.75rem] lg:leading-[1.06]">
              Test missions in simulation before spinning props
            </h2>
            <p className="mt-4 text-base leading-relaxed text-muted-foreground sm:text-lg">
              Run new plugins, geofence edges, and failsafe drills in 1-drone or 3-drone Gazebo Harmonic simulation, then deploy the same stack to field airframes.
            </p>
          </div>

          <div className="mt-12 grid border-y border-border divide-y divide-border lg:grid-cols-2 lg:divide-x lg:divide-y-0">
            <div className="flex flex-col justify-between py-8 lg:py-10 lg:pr-10">
              <div>
                <div className="flex items-center justify-between gap-3">
                  <span className="font-mono text-xs font-medium tracking-[0.16em] text-primary uppercase">
                    01 · SITL Verified
                  </span>
                  <span className="font-mono text-xs text-muted-foreground">
                    Ubuntu 22.04+
                  </span>
                </div>
                <h3 className="font-display mt-3 text-2xl font-bold tracking-tight text-foreground">
                  Local Simulation
                </h3>
                <p className="mt-2 text-sm leading-relaxed text-muted-foreground">
                  Fly a multi-drone fleet with live cameras, object detection, and ADS-B traffic on your workstation with no flight hardware.
                </p>
                <ul className="mt-7 space-y-3.5 border-t border-border pt-6 text-sm text-foreground">
                  {simSpecs.map((line) => (
                    <li key={line} className="flex items-start gap-3">
                      <span
                        aria-hidden="true"
                        className="mt-2 h-1.5 w-1.5 shrink-0 bg-primary"
                      />
                      <span className="leading-relaxed">{line}</span>
                    </li>
                  ))}
                </ul>
              </div>
              <div className="mt-8 pt-4">
                <Link
                  href="/docs/getting-started/quick-start"
                  className="font-mono text-xs font-medium tracking-wide text-primary no-underline transition-colors hover:text-foreground"
                >
                  Follow the SITL Quick Start
                </Link>
              </div>
            </div>

            <div className="flex flex-col justify-between py-8 lg:py-10 lg:pl-10">
              <div>
                <div className="flex items-center justify-between gap-3">
                  <span className="font-mono text-xs font-medium tracking-[0.16em] text-muted-foreground uppercase">
                    02 · Field Target
                  </span>
                  <span className="font-mono text-xs text-muted-foreground">
                    Holybro X500 V2
                  </span>
                </div>
                <h3 className="font-display mt-3 text-2xl font-bold tracking-tight text-foreground">
                  Field Hardware
                </h3>
                <p className="mt-2 text-sm leading-relaxed text-muted-foreground">
                  Move from laptop simulation to companion hardware without rewriting missions or API calls.
                </p>
                <ul className="mt-7 space-y-3.5 border-t border-border pt-6 text-sm text-foreground">
                  {hardwareSpecs.map((line) => (
                    <li key={line} className="flex items-start gap-3">
                      <span
                        aria-hidden="true"
                        className="mt-2 h-1.5 w-1.5 shrink-0 bg-muted-foreground/60"
                      />
                      <span className="leading-relaxed">{line}</span>
                    </li>
                  ))}
                </ul>
              </div>
              <div className="mt-8 pt-4">
                <Link
                  href="/docs/getting-started/pixhawk_drone_deployment"
                  className="font-mono text-xs font-medium tracking-wide text-primary no-underline transition-colors hover:text-foreground"
                >
                  Pixhawk &amp; companion deployment guide
                </Link>
              </div>
            </div>
          </div>
        </Container>
      </Section>

      {/* 6. Full-Bleed Dark Aerospace Closing Band */}
      <section className="relative overflow-hidden bg-[#05070a] py-24 text-white sm:py-28">
        <div
          aria-hidden="true"
          className="pointer-events-none absolute inset-0 opacity-[0.045]"
          style={{
            backgroundImage:
              "linear-gradient(to right, rgba(255,255,255,0.6) 1px, transparent 1px), linear-gradient(to bottom, rgba(255,255,255,0.6) 1px, transparent 1px)",
            backgroundSize: "72px 72px",
          }}
        />
        <div
          aria-hidden="true"
          className="pointer-events-none absolute inset-x-0 top-0 h-px bg-gradient-to-r from-transparent via-[#22d3ee]/45 to-transparent"
        />

        <Container className="relative z-10">
          <div className="flex flex-col justify-between gap-10 lg:flex-row lg:items-end">
            <div className="max-w-2xl">
              <div className="font-mono text-[11px] font-medium tracking-[0.2em] text-[#22d3ee] uppercase">
                Ready for Takeoff
              </div>
              <h2 className="font-display mt-4 text-3xl font-bold tracking-[-0.03em] text-white sm:text-5xl lg:leading-[1.02]">
                Launch your first simulated flight
              </h2>
              <p className="mt-4 max-w-xl text-base leading-relaxed text-slate-300 sm:text-lg">
                Clone DroneOS, start the simulator, and command{" "}
                <code className="rounded bg-white/10 px-1.5 py-0.5 font-mono text-xs text-white">
                  drone1
                </code>{" "}
                from the CLI and Command Center on your workstation.
              </p>
            </div>

            <div className="flex flex-wrap items-center gap-3.5">
              <Link
                href="/docs/getting-started/quick-start"
                className="inline-flex h-12 items-center justify-center rounded-full bg-white px-7 text-sm font-semibold text-[#05070a] no-underline transition-colors hover:bg-slate-200"
              >
                Start in Simulation
              </Link>
              <Link
                href="/docs/architecture/system-overview"
                className="inline-flex h-12 items-center justify-center rounded-full border border-white/25 bg-white/8 px-7 text-sm font-medium text-white no-underline backdrop-blur-md transition-colors hover:border-white/45 hover:bg-white/16"
              >
                Read the Architecture
              </Link>
              <a
                href="https://github.com/ortegarod/drone-os"
                target="_blank"
                rel="noopener noreferrer"
                className="inline-flex h-12 items-center justify-center rounded-full px-4 font-mono text-xs font-medium tracking-wide text-slate-300 no-underline transition-colors hover:text-white"
              >
                GitHub
              </a>
            </div>
          </div>
        </Container>
      </section>
    </div>
  );
}
