import { describe, expect, it } from 'vitest';
import { batteryLabel } from '../src/model/format';
import { nextMission, Session } from '../src/model/session';
import { quaternionFromYaw } from '../src/model/tf';
import type { ConnectionStatus, Transport } from '../src/ros/transport';
import { MissionState, PowerSupply, type TopicMap, type TopicName } from '../src/ros/types';

class FakeTransport implements Transport {
  handlers = new Map<TopicName, (msg: never) => void>();
  published: [TopicName, unknown][] = [];
  status: (status: ConnectionStatus) => void = () => undefined;
  subscribe<T extends TopicName>(topic: T, handler: (msg: TopicMap[T]) => void) {
    this.handlers.set(topic, handler);
  }
  publish<T extends TopicName>(topic: T, msg: TopicMap[T]) {
    this.published.push([topic, msg]);
    return true;
  }
  onStatus(listener: (status: ConnectionStatus) => void) {
    this.status = listener;
  }
  connect() {
    this.status({ state: 'open', attempts: 0 });
  }
  close() {
    this.status({ state: 'closed', attempts: 1 });
  }
  emit<T extends TopicName>(topic: T, msg: TopicMap[T]) {
    this.handlers.get(topic)!(msg as never);
  }
}

const header = (frame_id = 'map') => ({ stamp: { sec: 0, nanosec: 0 }, frame_id });

const move = (x: number) => ({
  transforms: [
    {
      header: header(),
      child_frame_id: 'base_footprint',
      transform: { translation: { x, y: 0, z: 0 }, rotation: quaternionFromYaw(0) },
    },
  ],
});

const status = (state: number, place: string, distance: number) => ({
  header: header(),
  state,
  place,
  distance_remaining: distance,
  detail: '',
});

const origin = { position: { x: 0, y: 0, z: 0 }, orientation: quaternionFromYaw(0) };

function setup() {
  const transport = new FakeTransport();
  const session = new Session(transport, () => 1000);
  session.start();
  return { transport, session };
}

describe('session message handling', () => {
  it('logs what was heard, understood and said, in order', () => {
    const { transport, session } = setup();
    transport.emit('/voice/transcript', { data: 'go to area A' });
    transport.emit('/voice/command', {
      header: header(),
      transcript: 'go to area A',
      action: 1,
      place: 'area A',
      confidence: 0.9,
    });
    transport.emit('/voice/say', { data: 'Going.' });
    expect(session.ui.get().log.map((e) => e.kind)).toEqual(['heard', 'understood', 'said']);
    expect(new Set(session.ui.get().log.map((e) => e.id)).size).toBe(3);
  });

  it('caps the log', () => {
    const { transport, session } = setup();
    for (let i = 0; i < 130; i++) transport.emit('/voice/say', { data: `${i}` });
    expect(session.ui.get().log).toHaveLength(100);
  });

  it('places lidar returns in the map using the lidar frame, skipping invalid ranges', () => {
    const { transport, session } = setup();
    transport.emit('/tf', move(1));
    transport.emit('/scan', {
      header: header('base_footprint'),
      angle_min: 0,
      angle_increment: Math.PI / 2,
      range_min: 0.1,
      range_max: 10,
      ranges: [2, null, 50, 0.01],
    });
    expect(session.world.scan).toEqual([{ x: 3, y: 0 }]);
  });

  it('draws the trail, breaking it where the pose jumps', () => {
    const { transport, session } = setup();
    for (const x of [0, 0.01, 0.2, 5]) transport.emit('/tf', move(x));
    expect(session.world.trail).toEqual([{ x: 0, y: 0 }, { x: 0.2, y: 0 }, null, { x: 5, y: 0 }]);
  });

  it('drops the planned path once the robot stops heading there', () => {
    const { transport, session } = setup();
    transport.emit('/mission/status', status(MissionState.NAVIGATING, 'area A', 5));
    transport.emit('/plan', {
      header: header(),
      poses: [{ pose: { position: { x: 1, y: 2, z: 0 }, orientation: quaternionFromYaw(0) } }],
    });
    expect(session.world.path).toEqual([{ x: 1, y: 2 }]);
    transport.emit('/mission/status', status(MissionState.IDLE, '', 0));
    expect(session.world.path).toEqual([]);
  });

  it('shows the battery in whole percent and ignores one that is not measured', () => {
    const { transport, session } = setup();
    expect(session.ui.get().battery).toBeNull();
    transport.emit('/battery_state', { percentage: 0.999, power_supply_status: 1 });
    expect(session.ui.get().battery).toEqual({ percent: 99, status: PowerSupply.CHARGING });
    transport.emit('/battery_state', { percentage: null, power_supply_status: 0 });
    expect(session.ui.get().battery).toBeNull();
  });

  it('renders the battery only when something visible changed', () => {
    const { transport, session } = setup();
    let renders = 0;
    session.ui.subscribe(() => renders++);
    for (const percentage of [0.505, 0.504, 0.503]) {
      transport.emit('/battery_state', { percentage, power_supply_status: 2 });
    }
    expect(renders).toBe(1);
    transport.emit('/battery_state', { percentage: 0.503, power_supply_status: 1 });
    expect(renders).toBe(2);
  });

  it('names the state of the battery', () => {
    const label = (percent: number, status: number) => batteryLabel({ percent, status }).label;
    expect(label(80, PowerSupply.DISCHARGING)).toBe('On battery');
    expect(label(20, PowerSupply.DISCHARGING)).toBe('Low battery');
    expect(label(20, PowerSupply.CHARGING)).toBe('Charging');
    expect(label(100, PowerSupply.FULL)).toBe('Full');
  });

  it('keeps the planned path on the way to the charger', () => {
    const { transport, session } = setup();
    transport.emit('/mission/status', status(MissionState.DOCKING, 'charging station', 0));
    transport.emit('/plan', { header: header(), poses: [{ pose: { ...origin } }] });
    transport.emit('/mission/status', status(MissionState.DOCKING, 'charging station', 0));
    expect(session.world.path).toHaveLength(1);
    transport.emit('/mission/status', status(MissionState.CHARGING, 'charging station', 0));
    expect(session.world.path).toEqual([]);
  });

  it('tracks progress per goal', () => {
    let mission = nextMission(null, status(MissionState.NAVIGATING, 'area A', 8));
    mission = nextMission(mission, status(MissionState.NAVIGATING, 'area A', 2));
    expect(mission.distanceTotal).toBe(8);
    mission = nextMission(mission, status(MissionState.NAVIGATING, 'area B', 3));
    expect(mission.distanceTotal).toBe(3);
    expect(nextMission(mission, status(0, '', NaN)).distanceRemaining).toBe(0);
  });

  it('forgets the old map after reconnecting but keeps the conversation', () => {
    const { transport, session } = setup();
    transport.emit('/voice/say', { data: 'hi' });
    transport.emit('/tf', move(1));
    session.stop();
    expect(session.world.robot()).not.toBeNull();
    session.start();
    expect(session.world.robot()).toBeNull();
    expect(session.ui.get().log).toHaveLength(1);
  });

  it('publishes stop, text and audio with the specified shapes', () => {
    const { transport, session } = setup();
    session.sendStop();
    expect(session.sendText('   ')).toBe(false);
    session.sendAudio(Int16Array.of(1, -2), 16000, true);
    expect(transport.published).toEqual([
      [
        '/voice/command',
        { header: header('console'), transcript: 'stop', action: 3, place: '', confidence: 1 },
      ],
      [
        '/voice/audio_in',
        { header: header('console'), sample_rate: 16000, last: true, samples: [1, -2] },
      ],
    ]);
  });
});
