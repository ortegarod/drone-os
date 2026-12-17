import type { Metadata } from 'next';

export const metadata: Metadata = {
  title: 'DroneOS Documentation',
  description: 'Redirecting to the DroneOS documentation overview.',
  robots: { index: false, follow: true },
  alternates: {
    canonical: 'https://droneos.dev/docs/getting-started/overview',
  },
};

export default function DocsIndex() {
  return (
    <div className="flex min-h-screen items-center justify-center text-sm text-slate-500">
      <meta httpEquiv="refresh" content="0;url=/docs/getting-started/overview" />
      <a href="/docs/getting-started/overview">Redirecting to documentation…</a>
    </div>
  );
}
