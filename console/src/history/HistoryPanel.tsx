import { usePanel } from '../panels';
import { useState } from 'react';
import type { World } from '../model/session';
import { clock, duration, type History } from './history';
import { RouteMap } from './RouteMap';
import './history.css';

export function HistoryPanel({ world, history }: { world: World; history: History | null }) {
  const [open, setOpen] = usePanel('history');
  const [chosen, setChosen] = useState<number | null>(null);
  const missions = history?.missions ?? [];
  const mission = missions.find((m) => m.id === chosen) ?? missions[0];

  return (
    <>
      <button
        type="button"
        className="history-button"
        aria-expanded={open}
        onClick={() => setOpen(!open)}
      >
        History
      </button>
      {open && (
        <aside className="history-page" aria-label="Mission history">
          <header>
            <h2>Mission history</h2>
            <button type="button" onClick={() => setOpen(false)}>
              Close
            </button>
          </header>
          {!mission ? (
            <p>No missions yet. Give the robot something to do.</p>
          ) : (
            <>
              <RouteMap world={world} mission={mission} />
              <ul tabIndex={0} aria-label="Missions">
                {missions.map((m) => (
                  <li key={m.id}>
                    <button
                      type="button"
                      aria-pressed={m.id === mission.id}
                      onClick={() => setChosen(m.id)}
                    >
                      <strong>{m.command || 'on its own'}</strong>
                      <span className={`outcome ${m.outcome}`}>{m.outcome}</span>
                      <small>
                        {clock(m.started)} · {m.places.join(', ') || 'whole building'} ·{' '}
                        {m.metres.toFixed(1)} m · {duration(m.seconds)}
                      </small>
                    </button>
                  </li>
                ))}
              </ul>
            </>
          )}
          {history && history.commands.length > 0 && (
            <details>
              <summary>Every command ({history.commands.length} newest)</summary>
              <ol>
                {history.commands.map((c, i) => (
                  <li key={i}>
                    <small>{clock(c.at)}</small> {c.text}
                  </li>
                ))}
              </ol>
            </details>
          )}
        </aside>
      )}
    </>
  );
}
