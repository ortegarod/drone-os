import React, { createContext, useContext, useEffect, useState } from 'react';
import { autoLogin, currentSession, login, migrateLegacyKey, onAuthChange, Session, startTelemetry } from '../api/fleet';
import { Button, StatusDot } from './ui';

const OperatorContext = createContext('');
const RoleContext = createContext('');

/** Name of the logged-in operator. */
export const useOperator = () => useContext(OperatorContext);
/** Their role: admin, pilot or viewer. */
export const useRole = () => useContext(RoleContext);

const EXPIRY_WARNING_MS = 10 * 60 * 1000;

/** Shows a login form until the operator has a session (key login or auto-login), then renders the app. */
const LoginGate: React.FC<{ children: React.ReactNode }> = ({ children }) => {
  const [operator, setOperator] = useState<string | null>(null);
  const [role, setRole] = useState('');
  const [expiresAt, setExpiresAt] = useState<number | null>(null);
  const [now, setNow] = useState(Date.now());
  const [checking, setChecking] = useState(true);
  const [key, setKey] = useState('');
  const [error, setError] = useState('');
  const [submitting, setSubmitting] = useState(false);

  const enter = (s: Session) => {
    setOperator(s.operator);
    setRole(s.role || '');
    const t = s.expires_at ? Date.parse(s.expires_at) : NaN;
    setExpiresAt(Number.isFinite(t) ? t : null);
    setNow(Date.now());
    startTelemetry();
  };

  useEffect(() => {
    const off = onAuthChange(ok => {
      if (!ok) { setOperator(null); setRole(''); setExpiresAt(null); }
    });
    (async () => {
      // A key from an older version first (moved into a session, then deleted), then an existing
      // session, then auto-login if this browser is offered it; otherwise the key screen.
      let s = await migrateLegacyKey();
      if (!s) s = await currentSession();
      if (!s) {
        const auto = await autoLogin();
        s = auto.session;
        if (auto.reason) setError(auto.reason);
      }
      if (s) enter(s);
    })()
      .catch(() => setOperator(null))
      .finally(() => setChecking(false));
    return off;
  }, []);

  // Sessions end 12 h after login: warn 10 min before
  useEffect(() => {
    if (!operator || expiresAt === null) return undefined;
    const t = setInterval(() => setNow(Date.now()), 30_000);
    return () => clearInterval(t);
  }, [operator, expiresAt]);

  const submit = async (e: React.FormEvent) => {
    e.preventDefault();
    setError('');
    setSubmitting(true);
    try {
      enter(await login(key.trim()));
      setKey('');
    } catch (err: any) {
      setError(err?.message || 'Login failed');
    } finally {
      setSubmitting(false);
    }
  };

  if (checking) {
    return (
      <div className="login-screen">
        <div className="login-box">
          <div className="login-title">DRONEOS WEB INTERFACE</div>
          <div className="cc-hint">
            <StatusDot tone="busy" pulse /> Authenticating with Fleet API…
          </div>
        </div>
      </div>
    );
  }

  if (!operator) {
    return (
      <div className="login-screen">
        <form className="login-box" onSubmit={submit}>
          <div className="login-title">DRONEOS WEB INTERFACE</div>
          <label htmlFor="operator-key">Operator API Key</label>
          <input
            id="operator-key"
            type="password"
            autoComplete="current-password"
            placeholder="Paste operator key…"
            value={key}
            onChange={e => setKey(e.target.value)}
            autoFocus
          />
          <Button
            type="submit"
            variant="primary"
            wide
            disabled={!key.trim() || submitting}
            disabledReason={!key.trim() ? 'Enter your operator API key first' : submitting ? 'Signing in…' : undefined}
          >
            {submitting ? 'Signing in…' : 'Log in'}
          </Button>
          {error && <div className="login-error" role="alert">{error}</div>}
        </form>
      </div>
    );
  }

  const left = expiresAt === null ? Infinity : expiresAt - now;
  return (
    <OperatorContext.Provider value={operator}>
      <RoleContext.Provider value={role}>
        {left < EXPIRY_WARNING_MS && (
          <div className="session-expiry" role="status">
            Your session ends in {Math.max(0, Math.ceil(left / 60000))} min. Log out and back in to keep flying from this page.
          </div>
        )}
        {children}
      </RoleContext.Provider>
    </OperatorContext.Provider>
  );
};

export default LoginGate;
