import { useLayoutEffect, useRef } from 'react';
import { actionLabel, clock } from '../model/format';
import type { LogEntry } from '../model/session';
import { Action } from '../ros/types';

function Body({ entry }: { entry: LogEntry }) {
  if (entry.kind !== 'understood') return <p className="text">{entry.text}</p>;
  const percent = Math.round(Math.min(1, Math.max(0, entry.confidence)) * 100);
  const tone = entry.action === Action.UNKNOWN || percent < 60 ? 'low' : 'high';
  return (
    <p className={`intent intent-${tone}`}>
      <strong>{actionLabel(entry.action)}</strong>
      {entry.place && <span className="intent-place">{entry.place}</span>}
      <span className="confidence" title="Parser confidence">
        <span className="meter">
          <span style={{ width: `${percent}%` }} />
        </span>
        <span className="mono">{percent}%</span>
      </span>
    </p>
  );
}

const ROLE = { heard: 'Heard', understood: 'Understood', said: 'Robot' } as const;

export function LogPanel({ log }: { log: LogEntry[] }) {
  const list = useRef<HTMLDivElement>(null);
  const pinned = useRef(true);

  useLayoutEffect(() => {
    const el = list.current;
    if (el && pinned.current) el.scrollTop = el.scrollHeight;
  }, [log]);

  return (
    <section className="panel log-panel" aria-label="Conversation">
      <div className="panel-head">
        <h2>Conversation</h2>
      </div>
      {/* Robot answers are announced by the talk panel, without everything else listed here. */}
      <div
        ref={list}
        className="log-scroll"
        role="log"
        aria-live="off"
        aria-label="Conversation history"
        tabIndex={0}
        data-testid="log"
        onScroll={(event) => {
          const el = event.currentTarget;
          pinned.current = el.scrollHeight - el.scrollTop - el.clientHeight < 24;
        }}
      >
        <ol>
          {log.length === 0 && <li className="empty">Say "go to area A" or "explore".</li>}
          {log.map((entry) => (
            <li key={entry.id} className={`entry entry-${entry.kind}`}>
              <span className="role">{ROLE[entry.kind]}</span>
              <Body entry={entry} />
              <time className="mono">{clock(entry.time)}</time>
            </li>
          ))}
        </ol>
      </div>
    </section>
  );
}
