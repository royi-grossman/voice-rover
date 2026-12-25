import { useEffect, useRef, useState, useSyncExternalStore } from 'react';
import { CameraPanel } from '../components/CameraPanel';
import { LogPanel } from '../components/LogPanel';
import { MapPanel } from '../components/MapPanel';
import type { Config } from '../config';
import { Session } from '../model/session';
import { MissionState } from '../ros/types';
import { TapeTransport } from './player';
import type { Tape } from './recording';

const SPEEDS = [1, 2, 4, 8];
const TICK_MS = 100;

export const timecode = (ms: number): string => {
  const seconds = Math.floor(ms / 1000);
  return `${Math.floor(seconds / 60)}:${String(seconds % 60).padStart(2, '0')}`;
};

const stateName = (state: number): string =>
  Object.entries(MissionState)
    .find(([, value]) => value === state)?.[0]
    .toLowerCase() ?? 'unknown';

/** One recording on the console's own map, camera and conversation, with a timeline. */
export function ReplayView({ tape, config }: { tape: Tape; config: Config }) {
  const [{ transport, session }] = useState(() => {
    const transport = new TapeTransport(tape);
    return { transport, session: new Session(transport, transport.now) };
  });
  const ui = useSyncExternalStore(session.ui.subscribe, session.ui.get);
  const [position, setPosition] = useState(0);
  const [playing, setPlaying] = useState(true);
  const [speed, setSpeed] = useState(1);
  const ticks = useRef(0);

  const seek = (to: number) => {
    if (to < transport.position) session.rewind();
    transport.seek(to);
    setPosition(transport.position);
  };

  useEffect(() => {
    session.start();
    transport.seek(0);
    return () => session.stop();
  }, [session, transport]);

  useEffect(() => {
    let last = performance.now();
    const timer = setInterval(() => {
      const now = performance.now();
      const passed = now - last;
      last = now;
      if (playing && transport.position < tape.duration) {
        transport.seek(transport.position + passed * speed);
        setPosition(transport.position);
      } else if (++ticks.current % 10 === 0) {
        transport.refresh('/camera/image_raw/compressed');
        transport.refresh('/people/tracks');
      }
    }, TICK_MS);
    return () => clearInterval(timer);
  }, [playing, speed, tape, transport]);

  const ended = position >= tape.duration;
  const { mission } = ui;

  return (
    <div className="replay-view">
      <MapPanel
        session={session}
        ui={ui}
        config={{ ...config, capture: true }}
        title="Recorded map"
      />
      <div className="replay-side">
        <CameraPanel session={session} online recorded />
        <LogPanel log={ui.log} />
      </div>
      <div className="replay-bar">
        <button
          type="button"
          onClick={() => {
            if (ended) seek(0);
            setPlaying(ended || !playing);
          }}
        >
          {ended ? 'Again' : playing ? 'Pause' : 'Play'}
        </button>
        <input
          type="range"
          aria-label="Timeline"
          aria-valuetext={`${timecode(position)} of ${timecode(tape.duration)}`}
          min={0}
          max={tape.duration}
          step={100}
          value={position}
          onChange={(event) => seek(Number(event.target.value))}
        />
        <span className="mono" data-testid="replay-time">
          {timecode(position)} / {timecode(tape.duration)}
        </span>
        <select
          aria-label="Speed"
          value={speed}
          onChange={(event) => setSpeed(Number(event.target.value))}
        >
          {SPEEDS.map((factor) => (
            <option key={factor} value={factor}>
              {factor}×
            </option>
          ))}
        </select>
        <p className="mono" data-testid="replay-mission">
          {mission
            ? `${stateName(mission.state)}${mission.place ? ` · ${mission.place}` : ''}`
            : 'no mission status yet'}
        </p>
      </div>
    </div>
  );
}
