import type { BaseLayoutProps } from "fumadocs-ui/layouts/shared";

export function baseOptions(): BaseLayoutProps {
  return {
    githubUrl: "https://github.com/ortegarod/drone-os",
    nav: {
      url: "/",
      title: (
        <span className="inline-flex items-center gap-2.5 font-bold tracking-tight text-foreground">
          <img
            src="/brand/droneos-mark.svg"
            alt=""
            width="26"
            height="26"
            className="h-[26px] w-[26px] shrink-0 rounded-[6px]"
          />
          <span>
            Drone<span className="text-primary">OS</span>
          </span>
        </span>
      ),
    },
  };
}
