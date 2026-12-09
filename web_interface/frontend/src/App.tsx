import React from 'react';
import LoginGate, { useOperator } from './components/LoginGate';
import CommandCenter from './command/CommandCenter';
import { RouterProvider } from './router';
import { ThemeProvider } from './theme';
import './App.css';

const Main: React.FC = () => <CommandCenter operator={useOperator()} />;

const App: React.FC = () => (
  <ThemeProvider>
    <RouterProvider>
      <LoginGate>
        <Main />
      </LoginGate>
    </RouterProvider>
  </ThemeProvider>
);

export default App;
