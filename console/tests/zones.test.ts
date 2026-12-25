import { describe, expect, it } from 'vitest';
import { parseZones } from '../src/zones/zones';

describe('zones from the robot', () => {
  it('reads the list and leaves out what it does not understand', () => {
    const good = { kind: 'slow', min_x: 1, min_y: 2, max_x: 3, max_y: 4 };
    const list = JSON.stringify([good, { kind: 'other' }, null, { ...good, max_x: 'a' }]);
    expect(parseZones(list)).toEqual([{ kind: 'slow', from: { x: 1, y: 2 }, to: { x: 3, y: 4 } }]);
    expect(parseZones('{')).toEqual([]);
    expect(parseZones('{}')).toEqual([]);
  });
});
