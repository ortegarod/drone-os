import Link from "next/link";
import { Container, Section } from "@/components/site/marketing";
import CommandCenterShowcase from "@/components/site/CommandCenterShowcase";
import CodeShowcase from "@/components/site/CodeShowcase";
import HeroVideo from "@/components/site/HeroVideo";

const proofFacts = [
  { value: "Apache-2.0", label: "Open source on GitHub" },
  { value: "Stock PX4", label: "Unmodified autopilot firmware" },
  { value: "Linux Sim", label: "Test locally before flying" },
];

const outcomes = [
  {
    index: "01",
    title: "Run missions from a web Command Center, Python, or AI",
    detail:
      "Operators fly from a browser while developers and AI agents dispatch missions through the same API, with one active controller per drone.",
  },
  {
    index: "02",
    title: "Built-in safety that stays on the drone if the link drops",
    detail:
      "Geofences, landing-zone checks, and automatic return-home run onboard the drone, so safety stays active even if the ground connection drops.",
  },
  {
    index: "03",
    title: "Open source with no vendor lock-in",
    detail:
      "Read the full source code, adapt missions to your operation, and self-host under Apache-2.0 on stock PX4 hardware.",
  },
];

const planSteps = [
  {
    index: "01",
    title: "Test in simulation",
    detail:
      "Run the simulator on Ubuntu Linux with no drone needed to practice missions, boundaries, and lost-link behavior.",
  },
  {
    index: "02",
    title: "Connect your drone",
    detail:
      "Deploy the same DroneOS software onto your PX4 drone and companion computer without rewriting your missions.",
  },
  {
    index: "03",
    title: "Fly autonomously",
    detail:
      "Clear preflight checks, launch from the Command Center or API, and review the full flight record after landing.",
  },
];

export default function Home() {
  return (
    <div>
      {/* 1. Hero (StoryBrand Header) */}
      <HeroVideo />

      {/* 2. Stakes + Live Command Center Video Tour */}
      <Section className="border-b border-border">
        <Container>
          <CommandCenterShowcase />
        </Container>
      </Section>

      {/* 3. Guide + Value (Why Teams Trust DroneOS) */}
      <Section surface="muted" className="border-b border-border">
        <Container>
          <div className="grid items-start gap-12 lg:grid-cols-[0.86fr_1.14fr] lg:gap-14">
            <div>
              <div className="font-mono text-[11px] font-medium tracking-[0.2em] text-primary uppercase">
                02 / Why DroneOS
              </div>
              <h2 className="font-display mt-3 text-3xl font-bold tracking-[-0.03em] text-foreground sm:text-4xl lg:leading-[1.08]">
                Built in the open for autonomous drone missions
              </h2>
              <p className="mt-4 text-base leading-relaxed text-muted-foreground sm:text-lg">
                We know how frustrating it is to spend months building flight tools when you just want to run missions. Every line of DroneOS is open source under the Apache-2.0 license on GitHub, built on stock PX4, and ready to test live in simulation on your own Linux machine.
              </p>

              <div className="mt-8 grid grid-cols-3 divide-x divide-border border-y border-border py-4">
                {proofFacts.map((fact, idx) => (
                  <div key={fact.label} className={idx > 0 ? "pl-4 sm:pl-5" : ""}>
                    <div className="font-display text-lg font-bold tracking-tight text-foreground sm:text-xl">
                      {fact.value}
                    </div>
                    <div className="mt-1 font-mono text-[11px] tracking-wide text-muted-foreground uppercase">
                      {fact.label}
                    </div>
                  </div>
                ))}
              </div>

              <div className="mt-7">
                <Link
                  href="/docs/operations/bvlos-safety"
                  className="font-mono text-xs font-medium tracking-wide text-primary no-underline transition-colors hover:text-foreground"
                >
                  Read the full safety architecture
                </Link>
              </div>
            </div>

            <div className="divide-y divide-border border-y border-border">
              {outcomes.map((item) => (
                <div
                  key={item.index}
                  className="grid grid-cols-[2rem_1fr] gap-3 py-6 sm:gap-4 sm:py-7"
                >
                  <span className="pt-1 font-mono text-xs font-medium text-primary">
                    {item.index}
                  </span>
                  <div>
                    <h3 className="font-display text-lg font-semibold tracking-tight text-foreground">
                      {item.title}
                    </h3>
                    <p className="mt-2 text-sm leading-relaxed text-muted-foreground sm:text-base">
                      {item.detail}
                    </p>
                  </div>
                </div>
              ))}
            </div>
          </div>
        </Container>
      </Section>

      {/* 4. Three-Step Plan ("From Sim to Sky") */}
      <Section className="border-b border-border">
        <Container>
          <div className="flex flex-col gap-6 lg:flex-row lg:items-end lg:justify-between">
            <div className="max-w-2xl">
              <div className="font-mono text-[11px] font-medium tracking-[0.2em] text-primary uppercase">
                03 / The Plan
              </div>
              <h2 className="font-display mt-3 text-3xl font-bold tracking-[-0.03em] text-foreground sm:text-4xl lg:text-[2.75rem] lg:leading-[1.06]">
                From Sim to Sky
              </h2>
              <p className="mt-4 text-base leading-relaxed text-muted-foreground sm:text-lg">
                Start on your own Linux machine, verify your mission safely, and move the same software to real hardware when you are ready.
              </p>
            </div>

            <div className="flex flex-wrap items-center gap-4">
              <Link
                href="/docs/getting-started/quick-start"
                className="inline-flex h-11 items-center justify-center rounded-full bg-primary px-6 text-sm font-semibold text-primary-foreground no-underline transition-opacity hover:opacity-90"
              >
                Start in Simulation
              </Link>
              <Link
                href="/docs/getting-started/pixhawk_drone_deployment"
                className="font-mono text-xs font-medium tracking-wide text-primary no-underline transition-colors hover:text-foreground"
              >
                Hardware deployment guide
              </Link>
            </div>
          </div>

          <div className="mt-12 grid divide-y divide-border border-y border-border md:grid-cols-3 md:divide-x md:divide-y-0">
            {planSteps.map((step, idx) => (
              <div
                key={step.index}
                className={`py-8 md:py-10 ${
                  idx === 0
                    ? "md:pr-8"
                    : idx === 1
                    ? "md:px-8"
                    : "md:pl-8"
                }`}
              >
                <div className="font-mono text-xs font-medium tracking-[0.16em] text-primary">
                  STEP {step.index}
                </div>
                <h3 className="font-display mt-3 text-2xl font-bold tracking-tight text-foreground">
                  {step.title}
                </h3>
                <p className="mt-3 text-sm leading-relaxed text-muted-foreground sm:text-base">
                  {step.detail}
                </p>
              </div>
            ))}
          </div>
        </Container>
      </Section>

      {/* 5. Quick Developer Peek */}
      <Section surface="muted" className="border-b border-border">
        <Container>
          <div className="grid items-start gap-12 lg:grid-cols-[0.82fr_1.18fr] lg:gap-14">
            <div>
              <div className="font-mono text-[11px] font-medium tracking-[0.2em] text-primary uppercase">
                04 / Developer API
              </div>
              <h2 className="font-display mt-3 text-3xl font-bold tracking-[-0.03em] text-foreground sm:text-4xl lg:leading-[1.08]">
                Control your drones from code or AI
              </h2>
              <p className="mt-4 text-base leading-relaxed text-muted-foreground sm:text-lg">
                The Command Center, CLI, Python SDK, and job plugins all talk to the same Fleet API. Automate missions or connect AI agents over standard HTTP without installing robotics tooling on client machines.
              </p>

              <div className="mt-8 flex flex-col gap-3 border-t border-border pt-6 font-mono text-xs font-medium tracking-wide">
                <Link
                  href="/docs/sdk-reference/droneos-cli"
                  className="text-primary no-underline transition-colors hover:text-foreground"
                >
                  CLI and Python SDK reference
                </Link>
                <Link
                  href="/docs/sdk-reference/plugins"
                  className="text-primary no-underline transition-colors hover:text-foreground"
                >
                  Writing job plugins
                </Link>
                <Link
                  href="/docs/architecture/system-overview"
                  className="text-primary no-underline transition-colors hover:text-foreground"
                >
                  System architecture
                </Link>
              </div>
            </div>

            <div className="min-w-0">
              <CodeShowcase />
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
            <div className="max-w-xl">
              <div className="font-mono text-[11px] font-medium tracking-[0.2em] text-[#22d3ee] uppercase">
                From Sim to Sky
              </div>
              <h2 className="font-display mt-4 text-3xl font-bold tracking-[-0.03em] text-white sm:text-4xl lg:text-[2.75rem] lg:leading-[1.06]">
                Run autonomous drone missions without starting from scratch
              </h2>
              <p className="mt-4 max-w-lg text-base leading-relaxed text-slate-300 sm:text-lg">
                Clone DroneOS on Ubuntu Linux, launch the simulator, and fly your first simulated mission from the Command Center or CLI.
              </p>
            </div>

            <div className="flex shrink-0 flex-wrap items-center gap-3.5 lg:flex-nowrap">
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
