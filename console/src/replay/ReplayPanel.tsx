import { useState } from 'react';
import type { Config } from '../config';
import type { Session } from '../model/session';
import { usePanel } from '../panels';
import { readTape, type Tape } from './recording';
import { ReplayView } from './ReplayView';
import './replay.css';

export function ReplayPanel({
  session,
  config,
  online,
  recording,
}: {
  session: Session;
  config: Config;
  online: boolean;
  recording: string;
}) {
  const [open, setOpen] = usePanel('replay');
  const [loaded, setLoaded] = useState<{ tape: Tape; name: string; number: number } | null>(null);
  const [error, setError] = useState('');

  const load = async (file: File) => {
    setError('');
    try {
      const tape = readTape(new Uint8Array(await file.arrayBuffer()));
      setLoaded((last) => ({ tape, name: file.name, number: (last?.number ?? 0) + 1 }));
    } catch (problem) {
      setLoaded(null);
      setError(
        `Cannot read ${file.name}: ${problem instanceof Error ? problem.message : String(problem)}`,
      );
    }
  };

  return (
    <>
      <button
        type="button"
        className="replay-button"
        title={recording ? 'Recording' : undefined}
        aria-expanded={open}
        onClick={() => setOpen(!open)}
      >
        {recording && <span className="replay-dot" aria-hidden="true" />}
        Replay
      </button>
      {open && (
        // Below the header: Stop there stays in reach and still stops the live robot.
        <aside className="replay-page" aria-label="Replay">
          <header>
            <h2>Replay</h2>
            <button type="button" disabled={!online} onClick={() => session.record(!recording)}>
              {recording ? 'Stop recording' : 'Record'}
            </button>
            <label className="replay-open">
              Open recording
              <input
                type="file"
                accept=".mcap"
                onChange={(event) => {
                  const file = event.target.files?.[0];
                  event.target.value = '';
                  if (file) void load(file);
                }}
              />
            </label>
            <button type="button" onClick={() => setOpen(false)}>
              Close
            </button>
          </header>
          <p className="replay-note" role="status">
            {error ||
              (recording
                ? `Recording to out/bags/${recording}`
                : loaded
                  ? `${loaded.name}: a recording, not the robot as it is now`
                  : 'Record a run, then open the .mcap file from the folder out/bags.')}
          </p>
          {loaded && <ReplayView key={loaded.number} tape={loaded.tape} config={config} />}
        </aside>
      )}
    </>
  );
}
