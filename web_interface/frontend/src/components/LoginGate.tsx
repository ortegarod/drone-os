import React, { createContext, useContext, useEffect, useState } from 'react';
import { createSession, getKey, hasKey, login, onAuthChange, startTelemetry, api } from '../api/fleet';
import { Button, StatusDot } from './ui';

const OperatorContext = createContext('');
const RoleContext = createContext('');

/** Name of the logged-in operator. */
export const useOperator = () => useContext(OperatorContext);
/** Their role: admin, pilot or viewer. */
export const useRole = () => useContext(RoleContext);

/** Shows a login form until the operator has a valid fleet API key, then renders the app. */
const LoginGate: React.FC<{ children: React.ReactNode }> = ({ children }) => {
  const [operator, setOperator] = useState<string | null>(null);
  const [role, setRole] = useState('');

  useEffect(() => {
    if (operator) {
      api<{ role?: string }>('GET', '/me')
        .then(r => setRole(r.role || ''))
        .catch(() => setRole(''));
    } else {
      setRole('');
    }
  }, [operator]);

  const [checking, setChecking] = useState(true);
  const [key, setKey] = useState('');
  const [error, setError] = useState('');
  const [submitting, setSubmitting] = useState(false);

  useEffect(() => {
    const off = onAuthChange(ok => {
      if (!ok) setOperator(null);
    });
    if (hasKey()) {
      const storedKey = getKey();
      api<{ operator: string; role?: string }>('GET', '/me')
        .then(async r => {
          await createSession(storedKey);
          setOperator(r.operator);
          if (r.role) setRole(r.role);
          startTelemetry();
        })
        .catch(() => setOperator(null))
        .finally(() => setChecking(false));
    } else {
      fetch('/api/auto-login')
        .then(r => (r.ok ? r.json() : Promise.reject()))
        .then(d => login(d.key))
        .then(name => {
          setOperator(name);
          startTelemetry();
        })
        .catch(() => setOperator(null))
        .finally(() => setChecking(false));
    }
    return off;
  }, []);

  const submit = async (e: React.FormEvent) => {
    e.preventDefault();
    setError('');
    setSubmitting(true);
    try {
      setOperator(await login(key.trim()));
      setKey('');
      startTelemetry();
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

  return (
    <OperatorContext.Provider value={operator}>
      <RoleContext.Provider value={role}>
        {children}
      </RoleContext.Provider>
    </OperatorContext.Provider>
  );
};

export default LoginGate;
