// F8 Activity Strip: floating glass bottom bar with time, actor badge (person / plugin / system),
// drone, action, result, category filters, and collapsible body.
import React, { useMemo, useState } from 'react';
import { EmptyState, Glass, Icons, Section, SemanticState, StatusBadge } from '../components/ui';
import type { PluginInfo } from './apps/sandbox';

export interface LogEntry {
  time: string;
  operator: string;
  drone?: string;
  command: string;
  args?: Record<string, any>;
  ok: boolean;
  message?: string;
}

export type ActivityFilter = 'all' | 'people' | 'plugins' | 'safety';

const fmt = (v: number | null | undefined, d = 0) => (v == null || isNaN(v) ? '—' : v.toFixed(d));
const clock = (iso: string) => {
  const t = new Date(iso);
  return isNaN(t.getTime()) ? iso : t.toLocaleTimeString([], { hour12: false });
};

const SYSTEM_OPS = new Set(['px4', 'fleet-api', 'traffic', 'drone_core', 'onboard', 'detector', 'system', 'landing-check']);

function describe(e: LogEntry): string {
  const a = e.args || {};
  switch (e.command) {
    case 'takeoff':         return `Take off to ${a.altitude ?? '?'} m`;
    case 'goto':            return `Go to N${fmt(a.north)} E${fmt(a.east)}${a.altitude != null ? ` at ${a.altitude} m` : ''}`;
    case 'patrol':          return `Patrol ${(a.route || []).length} points × ${a.loops ?? 1} at ${a.altitude ?? '?'} m`;
    case 'return_home':     return 'Return home';
    case 'hold':            return 'Hold position';
    case 'land':            return 'Land';
    case 'kill':            return 'Emergency motor stop';
    case 'traffic_override': return 'Override traffic avoidance lockout';
    case 'orbit':           return `Orbit N${fmt(a.north)} E${fmt(a.east)}, r ${a.radius ?? '?'} m at ${a.speed ?? '?'} m/s`;
    case 'route':           return (a.points || []).length ? `Set route (${(a.points || []).length} pts)` : 'Clear route';
    case 'job_start':       return `Started ${a.plugin || ''} job${a.title ? ` '${a.title}'` : ''}`;
    case 'job_end':         return `${a.plugin || 'Job'} ended`;
    case 'take_control':    return e.message ? `Took control (${e.message})` : 'Took control';
    case 'release_control': return 'Released control';
    case 'geofence_set':    return `Saved geofence (${a.points ?? '?'} corners, max ${a.max_altitude_m ?? '?'} m)`;
    case 'geofence_clear':  return 'Removed geofence';
    default:                return e.message || e.command.replace(/_/g, ' ');
  }
}

function collapse(log: LogEntry[]): Array<{ e: LogEntry; n: number }> {
  const out: Array<{ e: LogEntry; n: number }> = [];
  for (const e of log) {
    const last = out[out.length - 1];
    if (
      last &&
      last.e.operator === e.operator &&
      last.e.drone === e.drone &&
      last.e.ok === e.ok &&
      last.e.command === e.command
    ) {
      last.n += 1;
    } else {
      out.push({ e, n: 1 });
    }
  }
  return out;
}

export function classifyActor(
  op: string,
  me: string,
  plugins: PluginInfo[]
): { category: 'people' | 'plugins' | 'safety'; state: SemanticState; label: string } {
  const lower = (op || '').toLowerCase();
  if (!op || SYSTEM_OPS.has(lower)) {
    return { category: 'safety', state: 'stale', label: (op || 'SYSTEM').toUpperCase() };
  }
  const plug = plugins.find(p => p.operator === op || p.id === op);
  if (plug) {
    return { category: 'plugins', state: 'ai', label: `AI · ${(plug.name || op).toUpperCase()}` };
  }
  if (op === me) {
    return { category: 'people', state: 'info', label: op.toUpperCase() };
  }
  return { category: 'people', state: 'info', label: op.toUpperCase() };
}

interface Props {
  log: LogEntry[];
  me?: string;
  plugins?: PluginInfo[];
  collapsed?: boolean;
  onToggleCollapse?: () => void;
}

const ActivityLog: React.FC<Props> = ({
  log,
  me = '',
  plugins = [],
  collapsed = false,
  onToggleCollapse,
}) => {
  const [filter, setFilter] = useState<ActivityFilter>('all');
  const { ChevronUp, ChevronDown } = Icons;

  const filtered = useMemo(() => {
    const rows = collapse(log);
    if (filter === 'all') return rows;
    return rows.filter(({ e }) => {
      const actor = classifyActor(e.operator, me, plugins);
      if (filter === 'safety') {
        return (
          actor.category === 'safety' ||
          !e.ok ||
          [
            'kill',
            'hold',
            'return_home',
            'land',
            'traffic_override',
            'traffic_alert',
            'traffic_avoidance_triggered',
            'traffic_avoidance_escalating',
            'traffic_avoidance_cleared',
            'traffic_avoidance_alert',
            'traffic_avoidance_failed',
            'landing_zone_occupied',
          ].includes(
            e.command
          )
        );
      }
      return actor.category === filter;
    });
  }, [log, filter, me, plugins]);

  const latest = filtered[0]?.e;

  return (
    <Glass
      float
      role="region"
      aria-label="Activity Strip"
      className={`v1-activity${collapsed ? ' is-collapsed' : ''}`}
    >
      <div className="v1-activity-head">
        <div className="v1-activity-title">
          <Section className="v1-activity-heading">Activity</Section>
          {collapsed && latest && (
            <span className="v1-activity-preview">
              <span className="mono">{clock(latest.time)}</span> · <span className="mono">{latest.drone || 'system'}</span> · {describe(latest)}
            </span>
          )}
        </div>

        <div className="v1-activity-controls">
          {!collapsed && (
            <div className="v1-filter-bar" role="group" aria-label="Filter activity">
              {(
                [
                  ['all', 'All'],
                  ['people', 'People'],
                  ['plugins', 'AI · Plugins'],
                  ['safety', 'Safety'],
                ] as Array<[ActivityFilter, string]>
              ).map(([id, label]) => (
                <button
                  key={id}
                  type="button"
                  className={`v1-filter-btn${filter === id ? ' is-active' : ''}`}
                  onClick={() => setFilter(id)}
                >
                  {label}
                </button>
              ))}
            </div>
          )}
          {onToggleCollapse && (
            <button
              type="button"
              className="v1-icon-btn"
              onClick={onToggleCollapse}
              title={collapsed ? 'Expand activity strip' : 'Collapse activity strip'}
              aria-label={collapsed ? 'Expand activity strip' : 'Collapse activity strip'}
              aria-expanded={!collapsed}
            >
              {collapsed ? <ChevronUp className="ui-icon--sm" /> : <ChevronDown className="ui-icon--sm" />}
            </button>
          )}
        </div>
      </div>

      {!collapsed && (
        <div className="v1-activity-rows">
          {filtered.slice(0, 12).map(({ e, n }, i) => {
            const actor = classifyActor(e.operator, me, plugins);
            return (
              <div key={i} className={`v1-activity-row${e.ok ? '' : ' is-fail'}`}>
                <span className="v1-act-time mono">{clock(e.time)}</span>
                <span className="v1-act-actor">
                  <StatusBadge state={actor.state} label={actor.label} />
                </span>
                <span className="v1-act-drone mono">{e.drone || '—'}</span>
                <span className="v1-act-desc">
                  {describe(e)}
                  {n > 1 && <span className="v1-muted mono"> ×{n}</span>}
                </span>
                <span className="v1-act-res" title={e.message || undefined}>
                  {e.ok ? (
                    <span className="v1-muted">Accepted</span>
                  ) : (
                    <StatusBadge state="crit" label={`REJECTED${e.message ? ` · ${e.message}` : ''}`} />
                  )}
                </span>
              </div>
            );
          })}
          {!filtered.length && (
            <EmptyState
              title="No matching activity"
              detail={log.length ? 'Try switching the activity filter.' : 'Commands and PX4 events appear here.'}
            />
          )}
        </div>
      )}
    </Glass>
  );
};

export default ActivityLog;
export { describe, collapse, clock };
