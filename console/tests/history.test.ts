import { describe, expect, it } from 'vitest';
import { duration, parseHistory } from '../src/history/history';

describe('mission history', () => {
  it('reads what the robot sends and refuses the rest', () => {
    expect(parseHistory('{"missions":[],"commands":[]}')).toEqual({ missions: [], commands: [] });
    expect(parseHistory('{"missions":1}')).toBeNull();
    expect(parseHistory('nonsense')).toBeNull();
  });

  it('writes durations', () => {
    expect(duration(42.4)).toBe('42 s');
    expect(duration(125)).toBe('2 min 5 s');
  });
});
