import Link from "next/link";

const docLinks = [
  { label: "Overview", href: "/docs/getting-started/overview" },
  { label: "Quick Start", href: "/docs/getting-started/quick-start" },
  { label: "Command Center", href: "/docs/web-interface/command-center" },
  { label: "BVLOS Safety", href: "/docs/operations/bvlos-safety" },
];

const projectLinks = [
  { label: "Roadmap", href: "/docs/roadmap/overview", external: false },
  { label: "Changelog", href: "/docs/changelog/overview", external: false },
  { label: "GitHub", href: "https://github.com/ortegarod/drone-os", external: true },
  { label: "Issues", href: "https://github.com/ortegarod/drone-os/issues", external: true },
];

export default function Footer() {
  return (
    <footer className="border-t border-border bg-muted/40 py-14 text-muted-foreground">
      <div className="mx-auto max-w-6xl px-5 sm:px-6 lg:px-8">
        <div className="grid gap-10 md:grid-cols-[1.35fr_1fr] md:gap-12">
          <div>
            <Link
              href="/"
              className="inline-flex items-center gap-2.5 text-foreground no-underline transition-opacity hover:opacity-90"
            >
              <img
                src="/brand/droneos-mark.svg"
                alt=""
                width="28"
                height="28"
                className="h-7 w-7 shrink-0 rounded-[6px]"
              />
              <span className="text-base font-bold tracking-tight text-foreground">
                Drone<span className="text-primary">OS</span>
              </span>
            </Link>
            <p className="mt-3 max-w-md text-sm leading-relaxed text-muted-foreground">
              Autonomous drone fleet platform on stock PX4 Autopilot and ROS 2 — with a 6-screen Command Center, Fleet API, Python SDK &amp; CLI, and onboard BVLOS safety.
            </p>
            <p className="mt-4 font-mono text-xs text-muted-foreground">
              Open-source under Apache-2.0
            </p>
          </div>

          <div className="grid grid-cols-2 gap-8 sm:justify-self-end sm:gap-16">
            <div>
              <h2 className="text-sm font-semibold text-foreground">Documentation</h2>
              <ul className="mt-3 flex flex-col gap-2.5 text-sm">
                {docLinks.map((item) => (
                  <li key={item.href}>
                    <Link
                      href={item.href}
                      className="text-muted-foreground no-underline transition-colors hover:text-foreground"
                    >
                      {item.label}
                    </Link>
                  </li>
                ))}
              </ul>
            </div>

            <div>
              <h2 className="text-sm font-semibold text-foreground">Project</h2>
              <ul className="mt-3 flex flex-col gap-2.5 text-sm">
                {projectLinks.map((item) => (
                  <li key={item.href}>
                    {item.external ? (
                      <a
                        href={item.href}
                        target="_blank"
                        rel="noopener noreferrer"
                        className="text-muted-foreground no-underline transition-colors hover:text-foreground"
                      >
                        {item.label}
                      </a>
                    ) : (
                      <Link
                        href={item.href}
                        className="text-muted-foreground no-underline transition-colors hover:text-foreground"
                      >
                        {item.label}
                      </Link>
                    )}
                  </li>
                ))}
              </ul>
            </div>
          </div>
        </div>
      </div>
    </footer>
  );
}
