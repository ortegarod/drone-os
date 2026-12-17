import { llms } from 'fumadocs-core/source';
import { source } from '@/lib/source';

export const revalidate = false;

export function GET() {
  const indexBody = llms(source)
    .index()
    .replace(/^#\s*Docs\s*\n*/i, '');

  const content = [
    '# DroneOS',
    '',
    '> Open-source software for running autonomous drone missions on stock PX4 without starting from scratch. Includes a web Command Center, onboard safety (geofences, landing checks, lost-link return-home), Python SDK, CLI, Fleet API, and an Ubuntu Linux simulator so teams can test before flying real drones.',
    '',
    '## Key Links',
    '- [Homepage](https://droneos.dev): Product overview and live simulated flight demo.',
    '- [GitHub Repository](https://github.com/ortegarod/drone-os): Apache-2.0 source code and issue tracker.',
    '- [Quick Start (Simulation)](/docs/getting-started/quick-start): Launch the Ubuntu Linux simulator and fly a first mission with no drone needed.',
    '',
    '## Documentation',
    indexBody.trimStart(),
  ].join('\n');

  return new Response(content, {
    headers: {
      'Content-Type': 'text/plain; charset=utf-8',
    },
  });
}
