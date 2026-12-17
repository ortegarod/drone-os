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
      "One active controller (admin, pilot, or running job plugin) commands an aircraft at a time. Viewer accounts and map inspection never interrupt flight.",
  },
  {
    icon: Radio,
    title: "Zero ROS 2 on client machines",
    detail:
      "Browsers, Python scripts, and AI agents connect over authenticated HTTP and WebSockets to the Fleet API (:8090), never directly to DDS or rosbridge.",
  },
  {
    icon: Cpu,
    title: "Live-installable job plugins",
    detail:
      "Register new autonomous jobs with droneos plugins install while the stack runs. Unhandled plugin exceptions or operator overrides safely unwind or return home.",
  },
  {
    icon: Terminal,
    title: "Audited command & event stream",
    detail:
      "Every arm, reposition, control handoff, object-detector sighting, and signed pre-flight receipt is logged with operator identity and timestamp.",
  },
];

const safetySpecs = [
  {
    title: "Lost-Link Return",
    locus: "PX4 Autopilot",
    detail:
      "PX4 triggers autonomous Return onboard after 10 s without a ground heartbeat (COM_DL_LOSS_T) plus 5 s hold (COM_FAIL_ACT_T) with NAV_DLL_ACT=2 and zero exempt modes (COM_DLL_EXCEPT=0), while the Fleet API blocks non-safety plugin commands.",
  },
  {
    title: "SORA 2.5 Stopping-Margin Geofence",
    locus: "PX4 + Companion",
    detail:
      "geofence_loader insets property polygons by JARUS SORA 2.5 reaction, GNSS, and braking margins (MPC_XY_VEL_MAX <= 8 m/s, MPC_ACC_HOR = 3 m/s²), loads backup rally pads, and verifies onboard fence hashes before launch.",
  },
  {
    title: "Onboard ADS-B Detect-and-Avoid",
    locus: "Companion",
    detail:
      "traffic_bridge and drone_core track cooperative ADS-B traffic and register fresh PX4 arming checks (DAA_PATROL, DAA_LANDING) so conflict maneuvers execute onboard even across WAN drops.",
  },
  {
    title: "Landing-Zone Camera Check (LZ_CHECK)",
    locus: "Companion",
    detail:
      "Before touchdown on Return, drone_landing and object_detector inspect Home and rally pads via camera, diverting to a clear pad or holding overhead if occupied.",
  },
  {
    title: "FAA-Exportable .bundle.zip Flight Logs",
    locus: "Companion + Fleet API",
    detail:
      "flight_spooler logs 4 Hz telemetry on the drone across link drops, pulls PX4 .ulg logs over MAVLink after disarm, backfills gaps on reconnect, and exports signed archives with SUMMARY.md and SHA256SUMS.txt.",
  },
];

const simSpecs = [
  "1-drone Quick Start and full 3-drone Gazebo Harmonic Baylands SITL on Ubuntu 22.04+",
  "Stock PX4 Autopilot v1.18.0 paired with ROS 2 Humble and Micro XRCE-DDS v2.4.2",
  "End-to-end camera streaming, CPU/Edge TPU object detection, polygon geofences, and ADS-B traffic injection",
  "All 5 bundled job plugins (Patrol, Inspect, Search, Follow, Dispatch) verified in automated CI",
];

const hardwareSpecs = [
  "Target airframe: Holybro X500 V2 quadrotor with Pixhawk 6C flight controller running stock PX4 v1.18.0",
  "Companion compute: Raspberry Pi 5 or Jetson Orin Nano running containerized drone_core and flight_spooler",
  "Localhost-only onboard DDS discovery (UXRCE_DDS_PTCFG=1) isolated from WAN/cellular link jitter",
  "Identical Fleet API, CLI, and Command Center workflow over WireGuard/Tailscale VPN or LTE/5G backhaul (bench & flight campaign pending prior to v1.0 release)",
];

export default function Home() {
  return (
    <div>
      {/* 1. Hero */}
      <Section className="border-b border-border pt-12 pb-16 sm:pt-16 sm:pb-20 lg:pt-20 lg:pb-24">
        <Container>
          <div className="max-w-3xl">
            <h1 className="text-4xl font-bold tracking-[-0.035em] text-foreground sm:text-5xl lg:text-[3.5rem] lg:leading-[1.08]">
              Autonomous drone fleets on stock PX4 and ROS 2.
            </h1>
            <p className="mt-5 max-w-2xl text-lg leading-relaxed text-muted-foreground sm:text-xl">
              Operate simulated and field PX4 aircraft through a 6-screen Command Center, single-gateway Fleet API, Python SDK &amp; CLI, 5 live job plugins, and onboard BVLOS safety.
            </p>

            <div className="mt-8 flex flex-wrap items-center gap-3.5">
              <Button asChild size="lg">
                <Link href="/docs/getting-started/quick-start">
                  <span>Quick Start (SITL)</span>
                  <ArrowRight className="h-4 w-4" aria-hidden="true" />
                </Link>
              </Button>
              <Button asChild variant="outline" size="lg">
                <Link href="/docs/getting-started/overview">Read the Docs</Link>
              </Button>
            </div>
          </div>

          {/* 3-column horizontal proof bar */}
          <div className="mt-10 grid grid-cols-1 gap-px overflow-hidden rounded-xl border border-border bg-border sm:grid-cols-3">
            <div className="bg-card px-5 py-4">
              <div className="font-mono text-sm font-semibold text-foreground">
                Stock PX4 v1.18.0
              </div>
              <p className="mt-1 text-sm text-muted-foreground">
                Unpatched flight control &amp; Gazebo Harmonic SITL
              </p>
            </div>
            <div className="bg-card px-5 py-4">
              <div className="font-mono text-sm font-semibold text-foreground">
                13-Check BVLOS Gate
              </div>
              <p className="mt-1 text-sm text-muted-foreground">
                Signed pre-flight readiness &amp; 33 pinned PX4 params
              </p>
            </div>
            <div className="bg-card px-5 py-4">
              <div className="font-mono text-sm font-semibold text-foreground">
                Sim-to-X500 Parity
              </div>
              <p className="mt-1 text-sm text-muted-foreground">
                Same Fleet API from laptop SITL to Pixhawk 6C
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
                Every operator, script, and plugin shares one gateway.
              </h2>
              <p className="mt-4 text-base leading-relaxed text-muted-foreground sm:text-lg">
                Whether you fly from the browser, automate sorties in Python, dispatch an AI agent via the CLI, or run a custom mission plugin, every command passes through the same Fleet API locks, geofence checks, and audit log.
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
                Safety enforced onboard the aircraft, not in a browser tab.
              </h2>
              <p className="mt-4 text-base leading-relaxed text-muted-foreground sm:text-lg">
                Flight-critical stabilization, geofence braking, and link-loss Return stay inside stock PX4, backed by companion-computer daemons that keep logging, avoiding traffic, and checking landing zones even if the ground link drops.
              </p>

              <div className="mt-6 rounded-xl border border-border bg-card p-5">
                <div className="font-mono text-xs text-muted-foreground">
                  config/bvlos_release.json
                </div>
                <p className="mt-2 text-sm leading-relaxed text-foreground">
                  When BVLOS Mode is active, the Fleet API refuses arm, takeoff, and job start (<code className="rounded bg-muted px-1.5 py-0.5 font-mono text-xs">HTTP 409</code>) unless all 13 pre-flight checks and 33 pinned PX4 parameters pass, writing an <code className="rounded bg-muted px-1.5 py-0.5 font-mono text-xs">HMAC-SHA256</code> receipt to the flight record.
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
              Simulation first, built for real aircraft.
            </h2>
            <p className="mt-3 text-base leading-relaxed text-muted-foreground sm:text-lg">
              Prove missions, failsafes, and custom plugins locally in Gazebo Harmonic before deploying the identical container stack to companion hardware.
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
                  Run a single quadrotor or the full 3-drone BVLOS stack on one workstation with zero physical flight hardware.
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
                  Deploy the exact same ROS 2 services and onboard safety nodes onto an airframe companion computer.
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
                Ready to fly your first simulated mission?
              </h2>
              <p className="mt-2 text-sm leading-relaxed text-muted-foreground sm:text-base">
                Spin up stock PX4 SITL, launch the DroneOS containers, and command <code className="rounded bg-card px-1.5 py-0.5 font-mono text-xs text-foreground">drone1</code> from the CLI and Command Center.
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
                  Explore on GitHub
                </a>
              </Button>
            </div>
          </div>
        </Container>
      </Section>
    </div>
  );
}
