import { describe, expect, it } from 'vitest';
import { toThings, where } from '../src/lookout/report';

const header = { stamp: { sec: 125, nanosec: 0 }, frame_id: 'map' };

describe('found on the floor', () => {
  it('reads a report and says where the thing is', () => {
    const [thing] = toThings({
      header,
      things: [
        {
          header,
          id: 1,
          pose: { position: { x: 1.04, y: 2, z: 0 }, orientation: { x: 0, y: 0, z: 0, w: 1 } },
          place: 'gate',
          distance: 1.2,
          photo: { format: 'jpeg', data: 'abc=' },
        },
      ],
    });
    expect(thing && where(thing)).toBe('1.2 m from gate (x 1.0 m, y 2.0 m)');
    expect(thing).toMatchObject({ time: '2 min 5 s', photo: 'abc=' });
  });
});
