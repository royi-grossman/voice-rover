import { describe, expect, it } from 'vitest';
import { parseThings, where } from '../src/lookout/report';

describe('found on the floor', () => {
  it('reads a report and says where the thing is', () => {
    const [thing] = parseThings(
      JSON.stringify({ things: [{ x: 1.04, y: 2, place: 'gate', distance: 1.2 }, {}] }),
    );
    expect(thing && where(thing)).toBe('1.2 m from gate (x 1.0 m, y 2.0 m)');
  });

  it('ignores what is not a report', () => {
    expect(parseThings('not json')).toEqual([]);
  });
});
