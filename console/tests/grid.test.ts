import { describe, expect, it } from 'vitest';
import {
  applyGridUpdate,
  cellColor,
  gridFromMessage,
  paintGrid,
  summarizeGrid,
} from '../src/model/grid';
import { quaternionFromYaw } from '../src/model/tf';
import type { OccupancyGrid } from '../src/ros/types';

const header = { stamp: { sec: 0, nanosec: 0 }, frame_id: 'map' };

const message = (width: number, height: number, data: number[], yaw = 0): OccupancyGrid => ({
  header,
  info: {
    resolution: 0.5,
    width,
    height,
    origin: { position: { x: -1, y: -2, z: 0 }, orientation: quaternionFromYaw(yaw) },
  },
  data,
});

describe('occupancy grid', () => {
  it('rejects a message whose size does not match', () => {
    expect(gridFromMessage(message(2, 2, [0, 0, 0]))).toBeNull();
    expect(gridFromMessage(message(0, 0, []))).toBeNull();
  });

  it('bounds only the known cells, in world coordinates', () => {
    const grid = gridFromMessage(message(4, 3, [-1, -1, -1, -1, -1, 0, 100, -1, -1, -1, -1, -1]))!;
    expect(summarizeGrid(grid)).toEqual({
      known: { minX: -0.5, minY: -1.5, maxX: 0.5, maxY: -1 },
      knownArea: 0.5,
    });
    expect(summarizeGrid(gridFromMessage(message(1, 1, [-1]))!).known).toBeNull();
  });

  it('honours a rotated origin', () => {
    const grid = gridFromMessage(message(2, 1, [0, 0], Math.PI / 2))!;
    const { known } = summarizeGrid(grid);
    expect(known!.minX).toBeCloseTo(-1.5);
    expect(known!.maxY).toBeCloseTo(-1);
  });

  it('paints with the highest y at the top of the image', () => {
    const grid = gridFromMessage(message(1, 2, [100, -1]))!;
    const pixels = new Uint8ClampedArray(8);
    paintGrid(grid, pixels);
    expect([...pixels.slice(0, 4)]).toEqual([...cellColor(-1)]);
    expect([...pixels.slice(4)]).toEqual([...cellColor(100)]);
  });

  it('applies partial updates and refuses ones that do not fit', () => {
    const grid = gridFromMessage(message(3, 3, Array<number>(9).fill(-1)))!;
    const update = { header, x: 1, y: 1, width: 2, height: 2, data: [1, 2, 3, 4] };
    expect(applyGridUpdate(grid, update)).toBe(true);
    expect([...grid.cells]).toEqual([-1, -1, -1, -1, 1, 2, -1, 3, 4]);
    expect(applyGridUpdate(grid, { ...update, x: 2 })).toBe(false);
    expect(applyGridUpdate(grid, { ...update, data: [1] })).toBe(false);
  });

  it('handles a 600 x 400 map well inside a 1 Hz budget', () => {
    const msg = message(600, 400, Array<number>(240_000).fill(0));
    const pixels = new Uint8ClampedArray(240_000 * 4);
    const start = performance.now();
    const grid = gridFromMessage(msg)!;
    summarizeGrid(grid);
    paintGrid(grid, pixels);
    expect(performance.now() - start).toBeLessThan(250);
  });
});
