import { describe, expect, it } from 'vitest';
import { parseInventory, toCsv } from '../src/inventory/inventory';

describe('inventory', () => {
  const item = { name: 'drills', x: 1, y: 2, where: 'at "A"', seen: 0, sightings: 3 };

  it('reads the list and drops what has no position', () => {
    expect(parseInventory(JSON.stringify([item, { name: 'x' }, null]))).toEqual([item]);
    expect(parseInventory('no')).toEqual([]);
  });

  it('exports CSV with quotes escaped', () => {
    expect(toCsv([item]).split('\n')[1]).toBe(
      '"drills","1","2","at ""A""","1970-01-01T00:00:00.000Z","3"',
    );
  });
});
