import React, { createContext, useCallback, useContext, useEffect, useMemo, useState } from 'react';

export type ScreenTab = 'fleet' | 'plan' | 'fly' | 'review' | 'settings';

export interface RouteState {
  path: string;
  tab: ScreenTab;
  preflight: boolean;
  param: string | null;
  navigate: (to: string, replace?: boolean) => void;
}

function parsePath(pathname: string): { tab: ScreenTab; preflight: boolean; param: string | null } {
  const clean = pathname.replace(/\/+$/, '') || '/fleet';
  if (clean === '/' || clean === '/fleet') {
    return { tab: 'fleet', preflight: false, param: null };
  }
  if (clean === '/plan/preflight') {
    return { tab: 'plan', preflight: true, param: null };
  }
  if (clean.startsWith('/plan')) {
    return { tab: 'plan', preflight: false, param: null };
  }
  if (clean.startsWith('/fly')) {
    const rest = clean.slice('/fly'.length).replace(/^\/+/, '');
    return { tab: 'fly', preflight: false, param: rest ? decodeURIComponent(rest) : null };
  }
  if (clean.startsWith('/review')) {
    const rest = clean.slice('/review'.length).replace(/^\/+/, '');
    return { tab: 'review', preflight: false, param: rest ? decodeURIComponent(rest) : null };
  }
  if (clean.startsWith('/settings')) {
    const rest = clean.slice('/settings'.length).replace(/^\/+/, '');
    return { tab: 'settings', preflight: false, param: rest ? decodeURIComponent(rest) : null };
  }
  return { tab: 'fleet', preflight: false, param: null };
}

const RouterContext = createContext<RouteState>({
  path: '/fleet',
  tab: 'fleet',
  preflight: false,
  param: null,
  navigate: () => {},
});

export const useRouter = () => useContext(RouterContext);

export const RouterProvider: React.FC<{ children: React.ReactNode }> = ({ children }) => {
  const [path, setPath] = useState(() => window.location.pathname || '/fleet');

  useEffect(() => {
    const onPop = () => setPath(window.location.pathname || '/fleet');
    window.addEventListener('popstate', onPop);
    return () => window.removeEventListener('popstate', onPop);
  }, []);

  const navigate = useCallback((to: string, replace = false) => {
    const target = to.startsWith('/') ? to : '/' + to;
    if (window.location.pathname !== target) {
      if (replace) window.history.replaceState(null, '', target);
      else window.history.pushState(null, '', target);
    }
    setPath(target);
  }, []);

  const parsed = useMemo(() => parsePath(path), [path]);

  const value = useMemo<RouteState>(
    () => ({ path, ...parsed, navigate }),
    [path, parsed, navigate]
  );

  return <RouterContext.Provider value={value}>{children}</RouterContext.Provider>;
};
