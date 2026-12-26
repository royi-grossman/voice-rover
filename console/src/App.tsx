import { useCallback, useEffect, useState, useSyncExternalStore } from 'react';
import { Player } from './audio/player';
import { usePushToTalk } from './audio/usePushToTalk';
import { HistoryPanel } from './history/HistoryPanel';
import { InventoryPanel } from './inventory/InventoryPanel';
import { Map3dPanel } from './map3d/Map3dPanel';
import { DrivePad } from './drive/DrivePad';
import { HealthPanel } from './diagnostics/HealthPanel';
import { ArmPanel } from './components/ArmPanel';
import { CameraPanel } from './components/CameraPanel';
import { Header } from './components/Header';
import { LogPanel } from './components/LogPanel';
import { MapPanel } from './components/MapPanel';
import { EngineeringButton, EngineeringPage } from './engineering/EngineeringPage';
import { MissionPanel } from './components/MissionPanel';
import { TablePanel } from './components/TablePanel';
import { TalkPanel } from './components/TalkPanel';
import type { Config } from './config';
import { MockCamera } from './mock/camera';
import { FoundThings } from './lookout/FoundThings';
import { MockTransport } from './mock/mockTransport';
import { PagesMenu } from './PagesMenu';
import { usePanel } from './panels';
import { PatrolPhotos } from './nightwatch/PatrolPhotos';
import { ReplayPanel } from './replay/ReplayPanel';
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
  const [engineering, setEngineering] = usePanel('engineering');
  const [tableOpen, setTableOpen] = useState(false);
  const [wantsArm, setWantsArm] = useState(config.arm);
  const showArm = wantsArm && ui.arm !== null;
  const talk = usePushToTalk(session, player, online);
  const drive = useCallback(
    (linear: number, angular: number) => void session.drive(linear, angular),
    [session],
  );

  useEffect(() => {
    if (config.engineering) setEngineering(true);
    // Only as the page opens: later the button decides.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);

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
      >
        {!config.capture && (
          <PagesMenu>
            <HistoryPanel world={session.world} history={ui.history} />
            <InventoryPanel items={ui.items} />
            <HealthPanel health={ui.health} online={online} />
            <PatrolPhotos visits={ui.visits} />
            <FoundThings things={ui.things} />
            <ReplayPanel
              session={session}
              config={config}
              online={online}
              recording={ui.recording}
            />
            <Map3dPanel world={session.world} />
            <DrivePad send={drive} />
            <EngineeringButton />
          </PagesMenu>
        )}
      </Header>
      {engineering ? (
        <EngineeringPage session={session} ui={ui} capture={config.capture} />
      ) : (
        <main className="layout">
          <div className="stage">
            {showArm ? (
              <ArmPanel
                session={session}
                onClose={
                  config.capture
                    ? undefined
                    : () => {
                        setWantsArm(false);
                      }
                }
              />
            ) : (
              <MapPanel session={session} ui={ui} config={config} />
            )}
          </div>
          {ui.table && !showArm && tableOpen && (
            <TablePanel
              session={session}
              table={ui.table}
              onClose={() => {
                setTableOpen(false);
              }}
            />
          )}
          {!showArm && !config.capture && (ui.arm !== null || ui.table) && (
            <div className="arm-tools">
              {ui.table && !tableOpen && (
                <button
                  type="button"
                  className="button"
                  onClick={() => {
                    setTableOpen(true);
                  }}
                >
                  Move the boxes
                </button>
              )}
              {ui.arm !== null && (
                <button
                  type="button"
                  className="button"
                  onClick={() => {
                    setWantsArm(true);
                  }}
                >
                  What the arm is thinking
                </button>
              )}
            </div>
          )}
          <MissionPanel session={session} ui={ui} capture={config.capture} />
          <div className="side">
            {!showArm && <CameraPanel session={session} online={online} capture={config.capture} />}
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
      )}
    </div>
  );
}
