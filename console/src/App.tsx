import { useEffect, useState, useSyncExternalStore } from 'react';
import { Player } from './audio/player';
import { usePushToTalk } from './audio/usePushToTalk';
import { CameraPanel } from './components/CameraPanel';
import { Header } from './components/Header';
import { LogPanel } from './components/LogPanel';
import { MapPanel } from './components/MapPanel';
import { MissionPanel } from './components/MissionPanel';
import { TablePanel } from './components/TablePanel';
import { TalkPanel } from './components/TalkPanel';
import type { Config } from './config';
import { MockCamera } from './mock/camera';
import { MockTransport } from './mock/mockTransport';
import { Session } from './model/session';
import { RosbridgeTransport } from './ros/rosbridge';

function createSession(config: Config): Session {
  return new Session(
    config.mock
      ? new MockTransport({ camera: new MockCamera(), prewarm: 66 })
      : new RosbridgeTransport(config.url),
  );
}

export function App({ config }: { config: Config }) {
  // Constructing these opens nothing; the effect below starts and stops them.
  const [session] = useState(() => createSession(config));
  const [player] = useState(() => new Player());

  useEffect(() => {
    const offAudio = session.onAudio((chunk) => {
      player.play(chunk);
    });
    const unlock = () => {
      player.unlock();
    };
    window.addEventListener('pointerdown', unlock);
    window.addEventListener('keydown', unlock);
    session.start();
    return () => {
      offAudio();
      player.hush();
      window.removeEventListener('pointerdown', unlock);
      window.removeEventListener('keydown', unlock);
      session.stop();
    };
  }, [session, player]);

  return <Console config={config} session={session} player={player} />;
}

function Console({
  config,
  session,
  player,
}: {
  config: Config;
  session: Session;
  player: Player;
}) {
  const ui = useSyncExternalStore(session.ui.subscribe, session.ui.get);
  const online = ui.connection.state === 'open';
  const [tableOpen, setTableOpen] = useState(false);
  const talk = usePushToTalk(session, player, online);

  useEffect(() => {
    const onKey = (event: KeyboardEvent) => {
      if (event.key === 'Escape' && !event.repeat && !event.defaultPrevented) session.sendStop();
    };
    window.addEventListener('keydown', onKey);
    return () => {
      window.removeEventListener('keydown', onKey);
    };
  }, [session]);

  return (
    <div className={config.capture ? 'app capture' : 'app'}>
      <Header
        config={config}
        connection={ui.connection}
        battery={ui.battery}
        stop={ui.stop}
        onStop={() => session.sendStop()}
        onDismiss={() => {
          session.clearStop();
        }}
      />
      <main className="layout">
        <MapPanel session={session} ui={ui} config={config} />
        {ui.table && tableOpen && (
          <TablePanel
            session={session}
            table={ui.table}
            onClose={() => {
              setTableOpen(false);
            }}
          />
        )}
        {ui.table && !tableOpen && !config.capture && (
          <button
            type="button"
            className="button table-switch"
            onClick={() => {
              setTableOpen(true);
            }}
          >
            Move the boxes
          </button>
        )}
        <MissionPanel session={session} ui={ui} capture={config.capture} />
        <div className="side">
          <CameraPanel session={session} online={online} />
          <LogPanel log={ui.log} />
          <TalkPanel
            session={session}
            talk={talk}
            log={ui.log}
            player={player}
            online={online}
            mock={config.mock}
            capture={config.capture}
          />
        </div>
      </main>
    </div>
  );
}
