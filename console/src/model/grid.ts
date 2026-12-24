import type { OccupancyGrid, OccupancyGridUpdate } from '../ros/types';
import { yawFromQuaternion, type Pose2 } from './tf';

export interface Bounds {
  minX: number;
  minY: number;
  maxX: number;
  maxY: number;
}

export interface Grid {
  width: number;
  height: number;
  resolution: number;
  origin: Pose2;
  /** Row 0 is the bottom row (smallest y). -1 unknown, 0..100 occupancy. */
  cells: Int8Array;
}

export function gridFromMessage(msg: OccupancyGrid): Grid | null {
  const { width, height, resolution, origin } = msg.info;
  if (!(width > 0 && height > 0 && resolution > 0) || msg.data.length !== width * height) {
    return null;
  }
  return {
    width,
    height,
    resolution,
    origin: {
      x: origin.position.x,
      y: origin.position.y,
      yaw: yawFromQuaternion(origin.orientation),
    },
    cells: Int8Array.from(msg.data),
  };
}

/** Writes a partial update in place. Returns false if it does not fit the grid. */
export function applyGridUpdate(grid: Grid, u: OccupancyGridUpdate): boolean {
  if (u.x < 0 || u.y < 0 || u.x + u.width > grid.width || u.y + u.height > grid.height) {
    return false;
  }
  if (u.data.length !== u.width * u.height) return false;
  for (let row = 0; row < u.height; row++) {
    grid.cells.set(
      u.data.slice(row * u.width, (row + 1) * u.width),
      (u.y + row) * grid.width + u.x,
    );
  }
  return true;
}

export interface GridSummary {
  /** World-frame box around every known cell, or null if the map is empty. */
  known: Bounds | null;
  knownArea: number;
}

export function summarizeGrid(grid: Grid): GridSummary {
  const { width, height, resolution, origin, cells } = grid;
  let minCol = width;
  let minRow = height;
  let maxCol = -1;
  let maxRow = -1;
  let count = 0;
  for (let row = 0, i = 0; row < height; row++) {
    for (let col = 0; col < width; col++, i++) {
      if (cells[i]! < 0) continue;
      count++;
      if (col < minCol) minCol = col;
      if (col > maxCol) maxCol = col;
      if (row < minRow) minRow = row;
      if (row > maxRow) maxRow = row;
    }
  }
  if (count === 0) return { known: null, knownArea: 0 };

  const c = Math.cos(origin.yaw);
  const s = Math.sin(origin.yaw);
  const known: Bounds = { minX: Infinity, minY: Infinity, maxX: -Infinity, maxY: -Infinity };
  for (const col of [minCol, maxCol + 1]) {
    for (const row of [minRow, maxRow + 1]) {
      const x = origin.x + (c * col - s * row) * resolution;
      const y = origin.y + (s * col + c * row) * resolution;
      known.minX = Math.min(known.minX, x);
      known.minY = Math.min(known.minY, y);
      known.maxX = Math.max(known.maxX, x);
      known.maxY = Math.max(known.maxY, y);
    }
  }
  return { known, knownArea: count * resolution * resolution };
}

type Rgba = readonly [number, number, number, number];

const FREE: Rgba = [36, 50, 66, 255];
const WALL: Rgba = [190, 214, 233, 255];

/** Colour of a cell; unknown is transparent so the backdrop grid shows through. */
export function cellColor(value: number): Rgba {
  if (value < 0) return [0, 0, 0, 0];
  if (value >= 65) return WALL;
  const t = value / 65;
  return [
    Math.round(FREE[0] + (WALL[0] - FREE[0]) * t * 0.7),
    Math.round(FREE[1] + (WALL[1] - FREE[1]) * t * 0.7),
    Math.round(FREE[2] + (WALL[2] - FREE[2]) * t * 0.7),
    255,
  ];
}

const LUT = (() => {
  const lut = new Uint8ClampedArray(256 * 4);
  for (let byte = 0; byte < 256; byte++) {
    lut.set(cellColor(byte > 127 ? byte - 256 : byte), byte * 4);
  }
  return lut;
})();

/** Renders the grid to RGBA with the image's top row at the largest y. */
export function paintGrid(grid: Grid, pixels: Uint8ClampedArray): void {
  const { width, height, cells } = grid;
  const src = new Uint32Array(LUT.buffer);
  const dst = new Uint32Array(pixels.buffer, pixels.byteOffset, width * height);
  for (let row = 0; row < height; row++) {
    const from = row * width;
    const to = (height - 1 - row) * width;
    for (let col = 0; col < width; col++) dst[to + col] = src[cells[from + col]! & 0xff]!;
  }
}
