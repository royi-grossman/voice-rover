import { useEffect, useRef } from 'react';
import { usePanel } from '../panels';
import { wish } from './drive';
import './drive.css';

const PERIOD_MS = 100;
const KEYS = ['w', 'a', 's', 'd'];

/** Holding a button or one of W A S D drives; letting go stops. */
function Pad({ send }: { send: (linear: number, angular: number) => void }) {
  const held = useRef(new Set<string>());

  useEffect(() => {
    const keys = held.current;
    let moving = false;
    const tick = () => {
      const { linear, angular } = wish(keys);
      // One last zero after letting go, then silence.
      if (keys.size || moving) send(linear, angular);
      moving = keys.size > 0;
    };
    const down = (e: KeyboardEvent) => {
      const typing = e.target instanceof HTMLInputElement;
      if (!typing && !e.ctrlKey && !e.metaKey && KEYS.includes(e.key.toLowerCase())) {
        keys.add(e.key.toLowerCase());
        e.preventDefault();
      }
    };
    const up = (e: KeyboardEvent) => keys.delete(e.key.toLowerCase());
    // A window that loses the focus never hears the key come up.
    const drop = () => keys.clear();
    window.addEventListener('keydown', down);
    window.addEventListener('keyup', up);
    window.addEventListener('blur', drop);
    const timer = setInterval(tick, PERIOD_MS);
    return () => {
      clearInterval(timer);
      window.removeEventListener('keydown', down);
      window.removeEventListener('keyup', up);
      window.removeEventListener('blur', drop);
      keys.clear();
      if (moving) send(0, 0);
    };
  }, [send]);

  const button = (name: string, label: string) => (
    <button
      type="button"
      className={name}
      onPointerDown={(e) => {
        e.currentTarget.setPointerCapture(e.pointerId);
        held.current.add(name);
      }}
      onPointerUp={() => held.current.delete(name)}
      onPointerCancel={() => held.current.delete(name)}
      onContextMenu={(e) => e.preventDefault()}
    >
      {label}
    </button>
  );
  return (
    <div className="drive-buttons">
      {button('forward', 'Forward')}
      {button('left', 'Left')}
      {button('back', 'Back')}
      {button('right', 'Right')}
    </div>
  );
}

export function DrivePad({ send }: { send: (linear: number, angular: number) => void }) {
  const [open, setOpen] = usePanel('drive');
  return (
    <>
      <button
        type="button"
        className="drive-button"
        aria-expanded={open}
        onClick={() => setOpen(!open)}
      >
        Drive
      </button>
      {open && (
        <aside className="drive-pad" aria-label="Manual driving">
          <header>
            <h2>Manual driving</h2>
            <button type="button" onClick={() => setOpen(false)}>
              Close
            </button>
          </header>
          <Pad send={send} />
          <p>Hold a button, or W A S D. The robot still slows and stops before obstacles.</p>
        </aside>
      )}
    </>
  );
}
