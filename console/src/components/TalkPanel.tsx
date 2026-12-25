import { useState, type SyntheticEvent } from 'react';
import type { Player } from '../audio/player';
import type { PushToTalk } from '../audio/usePushToTalk';
import type { Session } from '../model/session';
import { MicIcon, SendIcon, SoundIcon } from './icons';

/** How far a finger may stray from the button before the recording ends. */
const SLIDE_OFF_PX = 20;

const isOff = (
  button: HTMLElement,
  { clientX: x, clientY: y }: { clientX: number; clientY: number },
) => {
  const box = button.getBoundingClientRect();
  return (
    x < box.left - SLIDE_OFF_PX ||
    x > box.right + SLIDE_OFF_PX ||
    y < box.top - SLIDE_OFF_PX ||
    y > box.bottom + SLIDE_OFF_PX
  );
};

const LABEL = { idle: 'Hold to talk', starting: 'Opening microphone', recording: 'Listening' };

export function TalkPanel({
  session,
  talk,
  player,
  online,
  mock,
  capture,
}: {
  session: Session;
  talk: PushToTalk;
  player: Player;
  online: boolean;
  mock: boolean;
  capture: boolean;
}) {
  const { state, error, notice, attachMeter, press, release } = talk;
  const [text, setText] = useState('');
  const [muted, setMuted] = useState(player.muted);

  const submit = (event: SyntheticEvent) => {
    event.preventDefault();
    if (session.sendText(text)) setText('');
  };

  return (
    <section className="panel talk-panel" aria-label="Talk to the robot">
      <div className="talk-row">
        <button
          type="button"
          data-talk
          ref={attachMeter}
          className={`talk talk-${state}`}
          disabled={!online}
          aria-pressed={state === 'recording'}
          onPointerDown={(event) => {
            if (event.button !== 0) return;
            event.currentTarget.setPointerCapture(event.pointerId);
            press();
          }}
          onPointerMove={(event) => {
            if (event.pointerType !== 'mouse' && isOff(event.currentTarget, event)) release();
          }}
          onPointerUp={release}
          onPointerCancel={release}
          onBlur={release}
          onContextMenu={(event) => {
            event.preventDefault();
          }}
          onKeyDown={(event) => {
            // Space is handled globally; Enter gets the same hold behaviour here.
            if (event.key === 'Enter' && !event.repeat) press();
          }}
          onKeyUp={(event) => {
            if (event.key === 'Enter') release();
          }}
        >
          <span className="level" />
          <MicIcon />
          <span className="talk-label">{LABEL[state]}</span>
          <kbd>Space</kbd>
        </button>
        {!capture && (
          <button
            type="button"
            className="icon-button"
            aria-pressed={muted}
            aria-label="Mute the robot's voice"
            title={muted ? 'Robot voice muted' : 'Mute robot voice'}
            onClick={() => {
              player.setMuted(!muted);
              setMuted(!muted);
            }}
          >
            <SoundIcon off={muted} />
          </button>
        )}
      </div>

      {error && (
        <p className="talk-error" role="alert">
          {error}
        </p>
      )}
      <p className="talk-notice" role="status">
        {notice}
      </p>

      {!capture && (
        <>
          <form className="text-form" onSubmit={submit}>
            <label className="visually-hidden" htmlFor="command">
              Type a command
            </label>
            <input
              id="command"
              value={text}
              placeholder='Type a command, for example "go to area B"'
              autoComplete="off"
              enterKeyHint="send"
              onChange={(event) => {
                setText(event.target.value);
              }}
            />
            <button type="submit" className="button" disabled={!online || !text.trim()}>
              <SendIcon />
              <span>Send</span>
            </button>
          </form>
          {mock && (
            <p className="hint">
              Mock mode does not analyse your audio; it replies with a scripted phrase.
            </p>
          )}
        </>
      )}
    </section>
  );
}
