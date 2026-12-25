import { useState, type SyntheticEvent } from 'react';
import { isRosbridgeUrl, saveUrl, type Config } from '../config';
import { batteryLabel } from '../model/format';
import type { Battery } from '../model/session';
import type { ConnectionStatus } from '../ros/transport';
import { BatteryIcon, GearIcon, LogoMark, StopIcon } from './icons';

function connectionLabel({ state, attempts }: ConnectionStatus): string {
  if (state === 'open') return 'Connected';
  return attempts > 0 ? `Reconnecting (attempt ${attempts})` : 'Connecting';
}

export function Header({
  config,
  connection,
  battery,
  onStop,
}: {
  config: Config;
  connection: ConnectionStatus;
  battery: Battery | null;
  onStop: () => boolean;
}) {
  const [settings, setSettings] = useState(false);
  const online = connection.state === 'open';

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
            </strong>
            <span className="mono">{config.mock ? 'in browser' : config.url}</span>
          </div>
        </div>

        {!config.capture && (
          <div className="settings">
            <button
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
                }}
              />
            )}
          </div>
        )}

        <button
          type="button"
          className="stop"
          onClick={onStop}
          disabled={!online}
          title="Stop the robot (Esc)"
        >
          <StopIcon />
          <span>Stop</span>
          <kbd>Esc</kbd>
        </button>
      </div>
    </header>
  );
}

function BatteryLevel({ battery }: { battery: Battery }) {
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
        onChange={(event) => {
          setUrl(event.target.value);
        }}
      />
      <p className="hint">{valid ? 'Saved in this browser.' : 'Use ws:// or wss://'}</p>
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
