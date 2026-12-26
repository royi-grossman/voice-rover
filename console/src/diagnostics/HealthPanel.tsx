import { usePanel } from '../panels';
import { useEffect, useState } from 'react';
import { isOld, STALE, type Health } from './health';
import './health.css';

const LABELS = ['ok', 'warning', 'error', 'stale'];

export function HealthPanel({ health, online }: { health: Health | null; online: boolean }) {
  const [open, setOpen] = usePanel('health');
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    const timer = setInterval(() => setNow(Date.now()), 2000);
    return () => clearInterval(timer);
  }, []);
  const shown = online && health && !isOld(health, now) ? health : null;

  return (
    <>
      <button
        type="button"
        className="health-button"
        aria-expanded={open}
        onClick={() => setOpen(!open)}
      >
        <span className={`dot level-${shown?.level ?? STALE}`} />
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
          {!shown ? (
            <p>Nothing reported.</p>
          ) : (
            shown.parts.map((part) => (
              <section key={part.name}>
                <h3>
                  <span className={`dot level-${part.level}`} />
                  {part.name}
                </h3>
                {!part.checks.length && <p>Nothing reported.</p>}
                <ul>
                  {part.checks.map((c) => (
                    <li key={c.name}>
                      <span className={`dot level-${c.level}`} />
                      <strong>{c.name}</strong>
                      <span>
                        {LABELS[c.level]}: {c.message}
                      </span>
                    </li>
                  ))}
                </ul>
              </section>
            ))
          )}
        </aside>
      )}
    </>
  );
}
