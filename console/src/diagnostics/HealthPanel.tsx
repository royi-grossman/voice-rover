import { usePanel } from '../panels';
import { useEffect, useState } from 'react';
import { aged, type Check } from './health';
import './health.css';

const LABELS = ['ok', 'warning', 'error', 'stale'];

export function HealthPanel({ checks, online }: { checks: Check[]; online: boolean }) {
  const [open, setOpen] = usePanel('health');
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    const timer = setInterval(() => setNow(Date.now()), 2000);
    return () => clearInterval(timer);
  }, []);
  // A report newer than the last tick is not old.
  const shown = online ? aged(checks, now) : [];
  const worst = shown.length ? Math.max(...shown.map((c) => c.level)) : 3;

  return (
    <>
      <button
        type="button"
        className="health-button"
        aria-expanded={open}
        onClick={() => setOpen(!open)}
      >
        <span className={`dot level-${worst}`} />
        Health
      </button>
      {open && (
        <aside className="health-page" aria-label="Diagnostics">
          <header>
            <h2>Diagnostics</h2>
            <button type="button" onClick={() => setOpen(false)}>
              Close
            </button>
          </header>
          {!shown.length ? (
            <p>Nothing reported.</p>
          ) : (
            <ul>
              {shown.map((c) => (
                <li key={c.name}>
                  <span className={`dot level-${c.level}`} />
                  <strong>{c.name}</strong>
                  <span>
                    {LABELS[c.level]}: {c.message}
                  </span>
                </li>
              ))}
            </ul>
          )}
        </aside>
      )}
    </>
  );
}
