import { describe, expect, it } from 'vitest';
import { parseIntent } from '../src/mock/intent';
import { MockTransport } from '../src/mock/mockTransport';
import { isFree, planPath } from '../src/mock/planner';
import { HOME, SIGNS, TOUR } from '../src/mock/world';
import { Session, type Battery } from '../src/model/session';
import { Action, MissionState, PowerSupply } from '../src/ros/types';

function setup() {
  const mock = new MockTransport({ realtime: false });
  const session = new Session(mock);
  session.start();
  const said = () =>
    session.ui
      .get()
      .log.flatMap((e) => (e.kind === 'said' ? [e.text] : []))
      .join(' | ');
  return { mock, session, said };
}

describe('mock intent parser', () => {
  it('recognises stop before anything else', () => {
    expect(parseIntent('go to area A, no, stop!').action).toBe(Action.STOP);
    expect(parseIntent('go to area b')).toMatchObject({ action: Action.GO_TO, place: 'area B' });
    expect(parseIntent('remember this as the dock')).toMatchObject({
      action: Action.REMEMBER,
      place: 'charging station',
    });
    expect(parseIntent('go charge').action).toBe(Action.CHARGE);
    expect(parseIntent('Charge yourself.').action).toBe(Action.CHARGE);
    expect(parseIntent('go to the charger')).toMatchObject({
      action: Action.GO_TO,
      place: 'charging station',
    });
    expect(parseIntent('make me a sandwich').action).toBe(Action.UNKNOWN);
  });
});

describe('mock warehouse', () => {
  it('can plan to every sign and tour waypoint', () => {
    for (const target of [...SIGNS.map((s) => s.stand), ...TOUR]) {
      expect(isFree(target), JSON.stringify(target)).toBe(true);
      expect(planPath(HOME, target), JSON.stringify(target)).not.toBeNull();
    }
  });

  it('explores for an unseen place, finds it and arrives', () => {
    const { mock, session, said } = setup();
    session.sendText('go to area A');
    mock.advance(1);
    expect(session.ui.get().mission?.state).toBe(MissionState.EXPLORING);
    mock.advance(40);
    expect(said()).toContain('I found area A.');
    expect(said()).toContain('Arrived at area A.');
    expect(session.ui.get().mission?.state).toBe(MissionState.SUCCEEDED);
    const robot = session.world.robot()!;
    expect(Math.hypot(robot.x - SIGNS[1]!.stand.x, robot.y - SIGNS[1]!.stand.y)).toBeLessThan(0.3);
  });

  it('charges on command and leaves the charger for the next goal', () => {
    const { mock, session, said } = setup();
    const battery = () => session.ui.get().battery as Battery;
    mock.advance(120);
    expect(battery()).toMatchObject({ percent: 82, status: PowerSupply.DISCHARGING });
    session.sendText('charge yourself');
    mock.advance(5);
    expect(said()).toContain("I'm on the charger.");
    expect(session.ui.get().mission?.state).toBe(MissionState.CHARGING);
    mock.advance(60);
    expect(battery()).toEqual({ percent: 100, status: PowerSupply.FULL });
    session.sendText('explore');
    mock.advance(5);
    expect(battery().status).toBe(PowerSupply.DISCHARGING);
  });

  it('stops at once and stays put', () => {
    const { mock, session } = setup();
    session.sendText('explore');
    mock.advance(5);
    session.sendStop();
    expect(session.ui.get().mission?.state).toBe(MissionState.IDLE);
    const before = session.world.robot()!;
    mock.advance(5);
    expect(session.world.robot()).toEqual(before);
  });

  it('maps and learns the whole building', { timeout: 60_000 }, () => {
    const { mock, session, said } = setup();
    session.sendText('explore');
    mock.advance(220);
    expect(said()).toContain('I have finished exploring.');
    expect(session.ui.get().places.map((p) => p.name)).toEqual(
      expect.arrayContaining(SIGNS.map((s) => s.name)),
    );
    expect(session.ui.get().map!.knownArea).toBeGreaterThan(300);
  });

  it('answers audio only when the utterance ends', () => {
    const { mock, session, said } = setup();
    session.sendAudio(new Int16Array(16000), 16000, false);
    mock.advance(2);
    expect(session.ui.get().log).toHaveLength(0);
    session.sendAudio(new Int16Array(0), 16000, true);
    mock.advance(2);
    expect(said()).toContain('area A');
  });
});
