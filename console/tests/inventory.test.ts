import { describe, expect, it } from 'vitest';
import { toCsv, toItems } from '../src/inventory/inventory';

describe('inventory', () => {
  const items = toItems({
    header: { stamp: { sec: 0, nanosec: 0 }, frame_id: 'map' },
    items: [
      {
        name: 'drills',
        position: { x: 1, y: 2.345, z: 0 },
        where: 'at "A"',
        seen: { sec: 60, nanosec: 0 },
        sightings: 3,
      },
    ],
  });

  it('reads the list', () => {
    expect(items).toEqual([
      { name: 'drills', x: 1, y: 2.345, where: 'at "A"', seen: 60, sightings: 3 },
    ]);
  });

  it('exports CSV with quotes escaped', () => {
    expect(toCsv(items).split('\n')[1]).toBe(
      '"drills","1.00","2.35","at ""A""","1970-01-01T00:01:00.000Z","3"',
    );
  });
});
