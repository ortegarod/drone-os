// S1 + S2 Top Bar Shell: DRONEOS logo, Fleet / Plan / Fly / Review tabs,
// fleet summary, alert count trigger, Fleet API state (+ full-width red banner on disconnect),
// theme toggle, operator + role + logout, and Settings (admins only).
import React from 'react';
import { logout } from '../api/fleet';
import { Button, Chip, Glass, StatusDot, Icons } from '../components/ui';
import { ScreenTab, useRouter } from '../router';
import { useTheme } from '../theme';
import { DroneReadiness } from './status';
import { AlertItem } from './alerts';

interface AppShellProps {
  operator: string;
  role: string;
  socketOpen: boolean;
  rosConnected: boolean;
  droneNames: string[];
  readinessMap: Record<string, DroneReadiness>;
  unackAlerts: AlertItem[];
  onToggleAlerts: () => void;
  children: React.ReactNode;
}

const TABS: Array<{ id: ScreenTab; label: string; to: string }> = [
  { id: 'fleet', label: 'Fleet', to: '/fleet' },
  { id: 'plan', label: 'Plan', to: '/plan' },
  { id: 'fly', label: 'Fly', to: '/fly' },
  { id: 'review', label: 'Review', to: '/review' },
];

const AppShell: React.FC<AppShellProps> = ({
  operator,
  role,
  socketOpen,
  rosConnected,
  droneNames,
  readinessMap,
  unackAlerts,
  onToggleAlerts,
  children,
}) => {
  const { tab, navigate } = useRouter();
  const { theme, toggleTheme } = useTheme();
  const isAdmin = role === 'admin';

  const totalDrones = droneNames.length;
  const flyingCount = droneNames.filter(n => readinessMap[n]?.kind === 'flying').length;
  const blockedCount = droneNames.filter(n => readinessMap[n]?.kind === 'blocked').length;

  const hasCritAlert = unackAlerts.some(a => a.severity === 'crit');
  const alertState = unackAlerts.length === 0 ? 'ok' : hasCritAlert ? 'crit' : 'warn';

  const apiLost = !socketOpen;
  const rosLost = socketOpen && !rosConnected;

  const roleLabel = role ? role[0].toUpperCase() + role.slice(1) : 'Pilot';

  const [menuOpen, setMenuOpen] = React.useState(false);
  const { TriangleAlert, OctagonAlert, Settings, Sun, Moon, LogOut, WifiOff } = Icons;

  return (
    <div className="v1-shell">
      <Glass className="v1-topbar">
        <button type="button" className="v1-logo" onClick={() => navigate('/fleet')} title="Fleet home">
          <span className="v1-logo-mark" aria-hidden>
            <svg viewBox="0 0 64 64" width="24" height="24" fill="none">
              <rect width="64" height="64" rx="14" fill="#070b11" />
              <rect x="0.75" y="0.75" width="62.5" height="62.5" rx="13.25" stroke="#1e293b" strokeWidth="1.5" />
              <path d="M 25.20 11.08 A 22.0 22.0 0 0 1 38.80 11.08 M 52.92 25.20 A 22.0 22.0 0 0 1 52.92 38.80 M 38.80 52.92 A 22.0 22.0 0 0 1 25.20 52.92 M 11.08 38.80 A 22.0 22.0 0 0 1 11.08 25.20" stroke="#22d3ee" strokeOpacity="0.75" strokeWidth="2.4" strokeLinecap="round" />
              <line x1="32" y1="6.2" x2="32" y2="11.2" stroke="#22d3ee" strokeWidth="2.8" strokeLinecap="round" />
              <g stroke="#e7eef5" strokeWidth="4.2" strokeLinecap="round">
                <line x1="26.6" y1="26.6" x2="21.9" y2="21.9" />
                <line x1="37.4" y1="26.6" x2="42.1" y2="21.9" />
                <line x1="26.6" y1="37.4" x2="21.9" y2="42.1" />
                <line x1="37.4" y1="37.4" x2="42.1" y2="42.1" />
              </g>
              <g stroke="#e7eef5" strokeWidth="3.2">
                <circle cx="17.5" cy="17.5" r="6.2" />
                <circle cx="46.5" cy="17.5" r="6.2" />
                <circle cx="17.5" cy="46.5" r="6.2" />
                <circle cx="46.5" cy="46.5" r="6.2" />
              </g>
              <circle cx="32" cy="32" r="7.5" stroke="#e7eef5" strokeWidth="3.2" />
              <g fill="#22d3ee">
                <circle cx="17.5" cy="17.5" r="2.2" />
                <circle cx="46.5" cy="17.5" r="2.2" />
                <circle cx="17.5" cy="46.5" r="2.2" />
                <circle cx="46.5" cy="46.5" r="2.2" />
                <circle cx="32" cy="32" r="3.6" />
              </g>
            </svg>
          </span>
          DRONEOS
        </button>

        <nav className="v1-nav" aria-label="Primary">
          {TABS.map(item => {
            const active = tab === item.id;
            return (
              <button key={item.id} type="button" className={`v1-nav-tab${active ? ' is-active' : ''}`}
                aria-current={active ? 'page' : undefined} onClick={() => navigate(item.to)}>
                {item.label}
              </button>
            );
          })}
        </nav>

        <div className="v1-spacer" />

        <div className="v1-topbar-right">
          <Chip title="Live fleet summary">
            <span>{totalDrones} {totalDrones === 1 ? 'drone' : 'drones'}</span>
            {flyingCount > 0 && <span style={{ color: 'var(--accent)' }}>{flyingCount} flying</span>}
            {blockedCount > 0 && <span style={{ color: 'var(--status-danger)' }}>{blockedCount} blocked</span>}
          </Chip>

          {unackAlerts.length > 0 && (
            <Chip tone={alertState === 'crit' ? 'crit' : 'warn'} onClick={onToggleAlerts} title="Open alerts"
              icon={alertState === 'crit' ? <OctagonAlert className="ui-icon" /> : <TriangleAlert className="ui-icon" />}>
              {unackAlerts.length} {unackAlerts.length === 1 ? 'alert' : 'alerts'}
            </Chip>
          )}

          {apiLost ? (
            <Chip tone="crit" icon={<WifiOff className="ui-icon" />} title="WebSocket disconnected from Fleet API">Fleet API lost</Chip>
          ) : rosLost ? (
            <Chip tone="warn" icon={<StatusDot tone="warn" />} title="Fleet API connected; waiting for rosbridge">Drone link</Chip>
          ) : (
            <Chip icon={<StatusDot tone="ok" />} title="Connected to Fleet API and rosbridge">Fleet API</Chip>
          )}

          <div className="v1-user-menu">
            <Chip onClick={() => setMenuOpen(o => !o)} aria-expanded={menuOpen} title={`Signed in as ${operator} (${roleLabel})`}
              icon={<span className="v1-avatar" aria-hidden>{(operator || '?')[0].toUpperCase()}</span>}>
              {operator} <span className="v1-muted">{roleLabel}</span>
            </Chip>
            {menuOpen && (
              <Glass className="v1-user-pop" role="menu" onMouseLeave={() => setMenuOpen(false)}>
                <div className="v1-user-pop-head"><b>{operator}</b>{roleLabel}</div>
                <Button variant="ghost" role="menuitem" onClick={() => { toggleTheme(); setMenuOpen(false); }}>
                  {theme === 'dark' ? <Sun className="ui-icon" /> : <Moon className="ui-icon" />}
                  {theme === 'dark' ? 'Light mode' : 'Dark mode'}
                </Button>
                <Button variant="ghost" role="menuitem" onClick={logout}><LogOut className="ui-icon" />Log out</Button>
              </Glass>
            )}
          </div>

          {isAdmin && (
            <Chip tone={tab === 'settings' ? 'active' : 'neutral'} onClick={() => navigate('/settings')}
              title="Settings (admins only)" aria-label="Settings" icon={<Settings className="ui-icon" />} />
          )}
        </div>
      </Glass>

      {apiLost && (
        <div className="v1-api-banner" role="alert">
          <OctagonAlert className="ui-icon" />
          <strong>Fleet API connection lost.</strong>
          <span>Telemetry is stale and commands can't reach the fleet. Reconnecting…</span>
        </div>
      )}
      {!apiLost && rosLost && (
        <div className="v1-api-banner v1-api-banner--warn" role="alert">
          <TriangleAlert className="ui-icon" />
          <strong>Drone link down.</strong>
          <span>The Fleet API is up, but its link to the drones is offline.</span>
        </div>
      )}

      <main className="v1-main">{children}</main>
    </div>
  );
};

export default AppShell;
