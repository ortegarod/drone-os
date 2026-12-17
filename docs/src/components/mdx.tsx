import { Callout } from 'fumadocs-ui/components/callout';
import { Card, Cards } from 'fumadocs-ui/components/card';
import { Step, Steps } from 'fumadocs-ui/components/steps';
import { Tab, Tabs } from 'fumadocs-ui/components/tabs';
import defaultMdxComponents from 'fumadocs-ui/mdx';
import type { MDXComponents } from 'mdx/types';
import type { ReactNode } from 'react';

export interface FigureProps {
  src: string;
  alt: string;
  caption?: ReactNode;
  width?: number | string;
  height?: number | string;
}

export function Figure({ src, alt, caption, width, height }: FigureProps) {
  return (
    <figure className="not-prose my-8">
      <div className="overflow-hidden rounded-xl border border-border bg-[#0b1017] shadow-[var(--frame-shadow)]">
        <img
          src={src}
          alt={alt}
          width={width}
          height={height}
          decoding="async"
          className="m-0 block h-auto w-full"
        />
      </div>
      {caption ? (
        <figcaption className="mt-2.5 px-2 text-center text-[13px] leading-relaxed text-muted-foreground">
          {caption}
        </figcaption>
      ) : null}
    </figure>
  );
}

export { Callout, Card, Cards, Step, Steps, Tab, Tabs };

export function getMDXComponents(components?: MDXComponents) {
  return {
    ...defaultMdxComponents,
    Callout,
    Card,
    Cards,
    Step,
    Steps,
    Tab,
    Tabs,
    Figure,
    ...components,
  } satisfies MDXComponents;
}

export const useMDXComponents = getMDXComponents;

declare global {
  type MDXProvidedComponents = ReturnType<typeof getMDXComponents>;
}
