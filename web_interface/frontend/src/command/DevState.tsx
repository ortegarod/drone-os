// Dev tab: raw telemetry + API health.
import React, { useEffect, useState } from 'react';
import type { FleetDrone } from '../api/fleet';
import { Badge, StatusDot } from '../components/ui';

interface Props {
  drone: string;
  d?: FleetDrone;
  connected: boolean;
  socket: boolean;
}

const DevState: React.FC<Props> = ({ drone, d, connected, socket }) => {
  const [health, setHealth] = useState<any>(null);
  useEffect(() => {
    fetch('/api/v1/health').then(r => r.json()).then(setHealth).catch(() => setHealth(null));
  }, [drone]);
  return (
    <div className="mn-block">
      <div className="mn-title">
        Raw Telemetry & Link Diagnostics
        <Badge tone={socket && connected ? 'ok' : 'bad'} mono>
          <StatusDot tone={socket && connected ? 'ok' : 'bad'} />
          <span>{socket ? 'WS open' : 'WS closed'} · {connected ? 'ROS linked' : 'ROS unlinked'}{health ? ` · ${health.drones} drones` : ''}</span>
        </Badge>
      </div>
      <pre className="mn-raw tabular-nums">{d ? JSON.stringify(d.raw ?? d, null, 2) : 'No drone telemetry selected'}</pre>
    </div>
  );
};

export default DevState;
