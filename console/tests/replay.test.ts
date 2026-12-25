import { describe, expect, it } from 'vitest';
import { sayings } from '../e2e/tape';
import { Session } from '../src/model/session';
import { TapeTransport } from '../src/replay/player';
import { readTape } from '../src/replay/recording';

const file = () =>
  sayings([
    [0, 'one'],
    [30, 'two'],
    [60, 'three'],
  ]);

const opened = async () => {
  const transport = new TapeTransport(readTape(await file()));
  const session = new Session(transport, transport.now);
  session.start();
  const said = () => session.ui.get().log.map((e) => (e.kind === 'said' ? e.text : ''));
  return { transport, session, said };
};

describe('replaying a recording', () => {
  it('reads the messages with their times', async () => {
    const tape = readTape(await file());
    expect(tape.duration).toBe(60000);
    expect(tape.start).toBe(1000);
    expect(tape.messages.map((m) => m.at)).toEqual([0, 30000, 60000]);
    expect(tape.messages[1]!.read()).toEqual({ data: 'two' });
  });

  it('delivers what had happened by then, stamped with its own time', async () => {
    const { transport, session, said } = await opened();
    transport.seek(31000);
    expect(said()).toEqual(['one', 'two']);
    expect(session.ui.get().log[1]!.time).toBe(1030000);
    transport.seek(100000);
    expect(transport.position).toBe(60000);
    expect(said()).toEqual(['one', 'two', 'three']);
  });

  it('starts over when going back', async () => {
    const { transport, session, said } = await opened();
    transport.seek(60000);
    session.rewind();
    transport.seek(10000);
    expect(said()).toEqual(['one']);
  });

  it('keeps what a cut off file still holds', async () => {
    const whole = await file();
    // The summary and the last message are gone.
    const text = new TextDecoder('latin1').decode(whole);
    const cut = readTape(whole.slice(0, text.indexOf('three')));
    expect(cut.messages).toHaveLength(2);
  });

  it('says so when the file is something else', () => {
    expect(() => readTape(new TextEncoder().encode('not a recording'))).toThrow();
  });

  it('cannot command anything', async () => {
    const { session } = await opened();
    expect(session.sendStop()).toBe(false);
  });
});
