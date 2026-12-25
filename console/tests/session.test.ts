import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { nextMission, PEOPLE_KEEP_MS, Session, STOP_CONFIRM_MS } from '../src/model/session';
import { quaternionFromYaw } from '../src/model/tf';
import type { ConnectionStatus, Transport } from '../src/ros/transport';
import { Action, MissionState, type TopicMap, type TopicName } from '../src/ros/types';

class FakeTransport implements Transport {
  handlers = new Map<TopicName, (msg: never) => void>();
  published: [TopicName, unknown][] = [];
  sends = true;
  status: (status: ConnectionStatus) => void = () => undefined;
  subscribe<T extends TopicName>(topic: T, handler: (msg: TopicMap[T]) => void) {
    this.handlers.set(topic, handler);
  }
  publish<T extends TopicName>(topic: T, msg: TopicMap[T]) {
    if (this.sends) this.published.push([topic, msg]);
    return this.sends;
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
  person: 0,
  detail: '',
});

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

  it('tracks progress per goal', () => {
    let mission = nextMission(null, status(MissionState.NAVIGATING, 'area A', 8));
    mission = nextMission(mission, status(MissionState.NAVIGATING, 'area A', 2));
    expect(mission.distanceTotal).toBe(8);
    mission = nextMission(mission, status(MissionState.NAVIGATING, 'area B', 3));
    expect(mission.distanceTotal).toBe(3);
    expect(nextMission(mission, status(0, '', NaN)).distanceRemaining).toBe(0);
  });

  it('shows the tracked people, and nobody once the robot falls silent about them', () => {
    vi.useFakeTimers();
    const { transport, session } = setup();
    const vector = (x: number, y: number) => ({ x, y, z: 0 });
    const person = (id: number, unseen: number) => ({
      id,
      pose: { pose: { position: vector(2, 1), orientation: quaternionFromYaw(0) } },
      twist: { twist: { linear: vector(0.5, 0) } },
      confidence: 0.8,
      unseen,
    });
    transport.emit('/people/tracks', { header: header(), people: [person(4, 0), person(5, 0.6)] });
    expect(session.world.people).toEqual([
      { id: 4, x: 2, y: 1, vx: 0.5, vy: 0, seen: true },
      { id: 5, x: 2, y: 1, vx: 0.5, vy: 0, seen: false },
    ]);
    vi.advanceTimersByTime(PEOPLE_KEEP_MS);
    expect(session.world.people).toEqual([]);
    vi.useRealTimers();
  });

  it('knows whom the robot follows', () => {
    const following = { ...status(MissionState.FOLLOWING, '', 1.6), person: 7 };
    expect(nextMission(null, following)).toMatchObject({ person: 7, distanceRemaining: 1.6 });
    // An older robot does not send the field.
    const older = { ...following, person: undefined } as unknown as typeof following;
    expect(nextMission(null, older).person).toBe(0);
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

describe('stop', () => {
  beforeEach(() => {
    vi.useFakeTimers();
  });
  afterEach(() => {
    vi.useRealTimers();
  });

  const echo = {
    header: header(),
    transcript: 'stop',
    action: Action.STOP,
    place: '',
    confidence: 1,
  };

  it('is settled once a moving robot reports that it has stopped', () => {
    const { transport, session } = setup();
    transport.emit('/mission/status', status(MissionState.NAVIGATING, 'area A', 5));
    expect(session.sendStop()).toBe(true);
    // Neither the echo of the command nor the next heartbeat proves that the robot stopped.
    transport.emit('/voice/command', echo);
    transport.emit('/mission/status', status(MissionState.NAVIGATING, 'area A', 4.9));
    expect(session.ui.get().stop).toBe('pending');
    transport.emit('/mission/status', status(MissionState.IDLE, '', 0));
    expect(session.ui.get().stop).toBe('idle');
    vi.advanceTimersByTime(STOP_CONFIRM_MS);
    expect(session.ui.get().stop).toBe('idle');
  });

  it.each([MissionState.EXPLORING, MissionState.FOLLOWING])(
    'warns when a robot in state %i does not react, until it stops',
    (state) => {
      const { transport, session } = setup();
      transport.emit('/mission/status', status(state, '', 0));
      session.sendStop();
      vi.advanceTimersByTime(STOP_CONFIRM_MS);
      expect(session.ui.get().stop).toBe('unconfirmed');
      transport.emit('/mission/status', status(MissionState.IDLE, '', 0));
      expect(session.ui.get().stop).toBe('idle');
    },
  );

  it('accepts the echo from a robot at rest, which has no new status to report', () => {
    const { transport, session } = setup();
    transport.emit('/mission/status', status(MissionState.IDLE, '', 0));
    session.sendStop();
    expect(session.ui.get().stop).toBe('pending');
    transport.emit('/voice/command', echo);
    expect(session.ui.get().stop).toBe('idle');
  });

  it('says when it was not sent, also after the connection returns', () => {
    const { transport, session } = setup();
    transport.sends = false;
    expect(session.sendStop()).toBe(false);
    vi.advanceTimersByTime(STOP_CONFIRM_MS);
    expect(session.ui.get().stop).toBe('failed');
    session.stop();
    session.start();
    transport.emit('/mission/status', status(MissionState.NAVIGATING, 'area A', 5));
    expect(session.ui.get().stop).toBe('failed');
    session.clearStop();
    expect(session.ui.get().stop).toBe('idle');
  });

  it('keeps the map when a silent connection comes back', () => {
    const { transport, session } = setup();
    transport.emit('/tf', move(1));
    transport.status({ state: 'silent', attempts: 0 });
    transport.status({ state: 'open', attempts: 0 });
    expect(session.world.robot()).not.toBeNull();
  });
});
