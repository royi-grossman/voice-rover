import { describe, expect, it } from 'vitest';
import { heatPixels } from '../src/heatmap/paint';

describe('heat layer', () => {
  it('leaves empty cells clear, makes hot ones opaque and flips the rows', () => {
    const grid = {
      width: 1,
      height: 2,
      resolution: 0.25,
      origin: { x: 0, y: 0, yaw: 0 },
      cells: Int8Array.from([0, 100]), // bottom row empty, top row hottest
    };
    const out = new Uint8ClampedArray(8);
    heatPixels(grid, [1, 2, 3], out);
    expect([...out]).toEqual([1, 2, 3, 210, 1, 2, 3, 0]);
  });
});
