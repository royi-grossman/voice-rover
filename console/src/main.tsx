import '@fontsource-variable/inter';
import '@fontsource-variable/jetbrains-mono';
import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';
import { App } from './App';
import { readConfig, savedUrl } from './config';
import './styles.css';

const config = readConfig(
  window.location.search,
  window.location.hostname,
  savedUrl(),
  import.meta.env.VITE_ROSBRIDGE_URL as string | undefined,
);

createRoot(document.getElementById('root')!).render(
  <StrictMode>
    <App config={config} />
  </StrictMode>,
);
