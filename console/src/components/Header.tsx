import { useRef, useState, type ReactNode, type SyntheticEvent } from 'react';
import { isRosbridgeUrl, saveUrl, type Config } from '../config';
import { batteryLabel } from '../model/format';
import type { Battery, StopState } from '../model/session';
import type { ConnectionStatus } from '../ros/transport';
import { BatteryIcon, GearIcon, LogoMark, StopIcon } from './icons';

function connectionLabel({ state, attempts }: ConnectionStatus): string {
  if (state === 'open') return 'Connected';
  if (state === 'silent') return 'No data from the robot';
  return attempts > 0 ? 'No connection, retrying' : 'Connecting';
}

function stopWarning(stop: StopState, online: boolean): string {
  if (stop === 'unconfirmed') return 'The robot has not confirmed the stop. Press Stop again.';
  if (stop !== 'failed') return '';
  return online
    ? 'Your last Stop was not sent. The connection is back: press Stop again.'
    : 'Stop was not sent: there is no connection to the robot.';
}

export function Header({
  config,
  connection,
  battery,
  stop,
  onStop,
  onDismiss,
  children,
}: {
  config: Config;
  connection: ConnectionStatus;
  battery: Battery | 'unknown' | null;
  stop: StopState;
  onStop: () => void;
  onDismiss: () => void;
  children?: ReactNode;
}) {
  const [settings, setSettings] = useState(false);
  const settingsButton = useRef<HTMLButtonElement>(null);
  const pressedAt = useRef(-Infinity);
  const online = connection.state === 'open';
  const warning = stopWarning(stop, online);

  return (
    <header className="header">
      <div className="brand">
        <LogoMark />
        <div>
          <h1>Voice Rover</h1>
          <p>Operator console</p>
        </div>
      </div>

      {config.mock && (
        <p className="mock-badge" data-testid="mock-badge">
          <strong>Simulated data</strong>
          <span>No robot is connected</span>
        </p>
      )}

      <div className="header-actions">
        {battery && <BatteryLevel battery={battery} />}

        <div className={`link ${online ? 'link-up' : 'link-down'}`} role="status">
          <span className="dot" />
          <div>
            <strong data-testid="connection">
              {config.mock ? 'Mock source' : connectionLabel(connection)}
              {connection.attempts > 0 && (
                // Hidden so that a screen reader is not told about every attempt.
                <span aria-hidden="true"> (attempt {connection.attempts})</span>
              )}
            </strong>
            <span className="mono">{config.mock ? 'in browser' : config.url}</span>
          </div>
        </div>

        {children}
        {!config.capture && (
          <div className="settings">
            <button
              ref={settingsButton}
              type="button"
              className="icon-button"
              aria-expanded={settings}
              aria-label="Connection settings"
              onClick={() => {
                setSettings(!settings);
              }}
            >
              <GearIcon />
            </button>
            {settings && (
              <SettingsForm
                config={config}
                onClose={() => {
                  setSettings(false);
                  settingsButton.current?.focus();
                }}
              />
            )}
          </div>
        )}

        {/* Never disabled: without a connection, pressing it says that nothing was sent. */}
        <button
          type="button"
          className={online ? 'stop' : 'stop stop-offline'}
          aria-disabled={!online}
          aria-keyshortcuts="Escape"
          title={online ? 'Stop the robot (Esc)' : 'No connection to the robot'}
          onPointerDown={(event) => {
            // Acts on contact. Browsers send no click for a second finger while the first one
            // holds the talk button, nor for a finger that slips.
            if (event.button !== 0) return;
            pressedAt.current = event.timeStamp;
            onStop();
          }}
          onClick={(event) => {
            // Keyboards and assistive technology; a click that follows a press is a repeat.
            if (event.timeStamp - pressedAt.current > 1000) onStop();
          }}
        >
          <StopIcon />
          <span>Stop</span>
          {online ? <kbd aria-hidden="true">Esc</kbd> : <small>No link</small>}
        </button>
      </div>

      {warning && (
        <div className="stop-warning" role="alert">
          <p>
            <strong>{warning}</strong> The robot may still be moving.
          </p>
          <button type="button" className="button" onClick={onDismiss}>
            Dismiss
          </button>
        </div>
      )}
    </header>
  );
}

function BatteryLevel({ battery }: { battery: Battery | 'unknown' }) {
  if (battery === 'unknown') {
    return (
      <div className="battery battery-unknown" data-testid="battery">
        <BatteryIcon level={0} charging={false} />
        <div>
          <strong className="mono">?</strong>
          <span>No battery data</span>
        </div>
      </div>
    );
  }
  const { label, tone } = batteryLabel(battery);
  return (
    <div className={`battery battery-${tone}`} data-testid="battery">
      <BatteryIcon level={battery.percent / 100} charging={tone === 'good'} />
      <div>
        <strong className="mono">{battery.percent}%</strong>
        <span>{label}</span>
      </div>
    </div>
  );
}

function SettingsForm({ config, onClose }: { config: Config; onClose: () => void }) {
  const [url, setUrl] = useState(config.url);
  const valid = isRosbridgeUrl(url);

  const apply = (event: SyntheticEvent) => {
    event.preventDefault();
    if (!valid) return;
    saveUrl(url);
    const next = new URL(window.location.href);
    next.searchParams.delete('ws');
    next.searchParams.delete('mock');
    window.location.assign(next);
  };

  return (
    <form
      className="popover"
      aria-label="Connection settings"
      onSubmit={apply}
      onKeyDown={(event) => {
        if (event.key === 'Escape') {
          event.preventDefault();
          onClose();
        }
      }}
    >
      <label htmlFor="ws-url">rosbridge address</label>
      <input
        id="ws-url"
        className="mono"
        value={url}
        spellCheck={false}
        autoFocus
        aria-invalid={!valid}
        aria-describedby="ws-url-hint"
        onChange={(event) => {
          setUrl(event.target.value);
        }}
      />
      <p className="hint" id="ws-url-hint">
        {valid ? 'Saved in this browser.' : 'Use ws:// or wss://'}
      </p>
      <div className="popover-actions">
        <button type="button" className="button" onClick={onClose}>
          Cancel
        </button>
        <button type="submit" className="button primary" disabled={!valid}>
          Connect
        </button>
      </div>
    </form>
  );
}
