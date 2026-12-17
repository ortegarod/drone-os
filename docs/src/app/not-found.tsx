import Link from 'next/link';
import Navbar from './components/Navbar';
import Footer from './components/Footer';

export default function NotFound() {
  return (
    <>
      <Navbar />
      <div className="flex min-h-screen flex-col pt-16 bg-background text-foreground">
        <main className="flex flex-1 items-center justify-center px-5 py-24">
          <div className="mx-auto max-w-lg text-center">
            <p className="font-mono text-sm font-medium text-primary">HTTP 404</p>
            <h1 className="mt-3 text-3xl font-semibold tracking-tight text-foreground sm:text-4xl">
              Page not found
            </h1>
            <p className="mt-4 text-base leading-relaxed text-muted-foreground">
              The documentation page or route you requested does not exist or has moved.
            </p>
            <div className="mt-8 flex flex-wrap items-center justify-center gap-3">
              <Link
                href="/"
                className="inline-flex h-10 items-center justify-center rounded-lg bg-primary px-5 text-sm font-medium text-primary-foreground no-underline transition-opacity hover:opacity-90"
              >
                Back to DroneOS
              </Link>
              <Link
                href="/docs/getting-started/overview"
                className="inline-flex h-10 items-center justify-center rounded-lg border border-border bg-card px-5 text-sm font-medium text-foreground no-underline transition-colors hover:bg-accent"
              >
                Browse Documentation
              </Link>
            </div>
          </div>
        </main>
        <Footer />
      </div>
    </>
  );
}
