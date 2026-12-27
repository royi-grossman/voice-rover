import { useCallback, useEffect, useRef, useState } from 'react';
import type { Session } from '../model/session';
import type { Player } from './player';
import { MicError, startRecording, type Recording } from './recorder';

const MAX_RECORDING_MS = 30_000;

export type TalkState = 'idle' | 'starting' | 'recording';

export interface PushToTalk {
  state: TalkState;
  error: string;
  notice: string;
  /** The element that receives the live input level as the CSS variable --level. */
  attachMeter: (element: HTMLElement | null) => void;
  press: () => void;
  release: () => void;
}

const isTextEntry = (target: EventTarget | null) =>
  target instanceof HTMLElement && target.matches('input, textarea, select, [contenteditable]');

/** Space should still activate a control the user reached with the keyboard. */
const isFocusedControl = (target: EventTarget | null) =>
  target instanceof HTMLElement &&
  target.matches('button:focus-visible:not([data-talk]), a:focus-visible');

export function usePushToTalk(session: Session, player: Player, online: boolean): PushToTalk {
  const [state, setState] = useState<TalkState>('idle');
  const [error, setError] = useState('');
  const [notice, setNotice] = useState('');
  const held = useRef(false);
  const busy = useRef(false);
  const recording = useRef<Recording | null>(null);
  const meter = useRef<HTMLElement | null>(null);
  const limit = useRef<ReturnType<typeof setTimeout> | undefined>(undefined);

  const attachMeter = useCallback((element: HTMLElement | null) => {
    meter.current = element;
  }, []);

  const end = useCallback((how: 'stop' | 'cancel') => {
    held.current = false;
    clearTimeout(limit.current);
    if (!recording.current) return;
    recording.current[how]();
    recording.current = null;
    meter.current?.style.setProperty('--level', '0');
    setState('idle');
  }, []);

  const release = useCallback(() => {
    end('stop');
  }, [end]);

  const press = useCallback(() => {
    if (!online || held.current || busy.current) return;
    held.current = true;
    busy.current = true;
    setError('');
    setNotice('');
    setState('starting');
    player.hush();
    // Cleared if the button is let go before the microphone opens, so nothing is sent.
    let live = true;
    startRecording(
      (samples, rate, last) => {
        if (live) session.sendAudio(samples, rate, last);
      },
      (level) => {
        meter.current?.style.setProperty('--level', Math.min(1, level * 7).toFixed(2));
      },
    )
      .then((started) => {
        if (!held.current) {
          live = false;
          started.stop();
          setState('idle');
          if (session.ui.get().connection.state === 'open') {
            setNotice('Microphone ready. Hold the button while you speak.');
          }
          return;
        }
        recording.current = started;
        setState('recording');
        limit.current = setTimeout(release, MAX_RECORDING_MS);
      })
      .catch((reason: unknown) => {
        held.current = false;
        setState('idle');
        setError(reason instanceof MicError ? reason.message : 'The microphone failed.');
      })
      .finally(() => {
        busy.current = false;
      });
  }, [online, player, session, release]);

  useEffect(() => {
    const down = (event: KeyboardEvent) => {
      if (event.code !== 'Space' || isTextEntry(event.target) || isFocusedControl(event.target)) {
        return;
      }
      event.preventDefault();
      if (!event.repeat) press();
    };
    const up = (event: KeyboardEvent) => {
      if (event.code !== 'Space' || !held.current) return;
      event.preventDefault();
      release();
    };
    window.addEventListener('keydown', down);
    window.addEventListener('keyup', up);
    window.addEventListener('blur', release);
    // Phones do not always blur the window when another app opens or the screen locks.
    const hidden = () => {
      if (document.visibilityState === 'hidden') release();
    };
    document.addEventListener('visibilitychange', hidden);
    return () => {
      window.removeEventListener('keydown', down);
      window.removeEventListener('keyup', up);
      window.removeEventListener('blur', release);
      document.removeEventListener('visibilitychange', hidden);
    };
  }, [press, release]);

  useEffect(
    () =>
      session.ui.subscribe(() => {
        if (!held.current || session.ui.get().connection.state === 'open') return;
        const recorded = recording.current !== null;
        // No final chunk: the robot must not act on half a sentence.
        end('cancel');
        setError(
          recorded
            ? 'The connection was lost while you were talking, so the robot may not have heard you.'
            : 'The connection was lost before recording started, so nothing was sent.',
        );
      }),
    [session, end],
  );

  useEffect(() => release, [release]);

  return { state, error, notice, attachMeter, press, release };
}
