import type { Grid } from '../model/grid';
import { worldToScreen, type Size, type View } from '../model/view';

type Rgb = readonly [number, number, number];

const ROBOT: Rgb = [70, 130, 255];
const MOVING: Rgb = [255, 110, 40];

export const HEAT_LEGEND = [
  ['Robot has been', `rgb(${ROBOT.join(' ')})`],
  ['Something moved', `rgb(${MOVING.join(' ')})`],
] as const;

/** RGBA of a heat grid, top row first. Empty cells are clear, hot ones nearly opaque. */
export function heatPixels(grid: Grid, colour: Rgb, out: Uint8ClampedArray): void {
  for (let row = 0; row < grid.height; row++) {
    for (let col = 0; col < grid.width; col++) {
      const value = grid.cells[row * grid.width + col]!;
      const at = ((grid.height - 1 - row) * grid.width + col) * 4;
      out.set([...colour, value > 0 ? 50 + value * 1.6 : 0], at);
    }
  }
}

/** Draws the two heat layers, one offscreen pixel per cell, smoothed when scaled up. */
export class HeatPainter {
  private readonly bitmaps = new WeakMap<Grid, HTMLCanvasElement>();

  draw(
    ctx: CanvasRenderingContext2D,
    size: Size,
    view: View,
    heat: { robot: Grid | null; moving: Grid | null },
  ): void {
    for (const [grid, colour] of [
      [heat.robot, ROBOT],
      [heat.moving, MOVING],
    ] as const) {
      if (!grid) continue;
      const origin = worldToScreen(view, size, grid.origin);
      const cell = grid.resolution * view.scale;
      ctx.drawImage(
        this.bitmap(grid, colour),
        origin.x,
        origin.y - grid.height * cell,
        grid.width * cell,
        grid.height * cell,
      );
    }
  }

  private bitmap(grid: Grid, colour: Rgb): HTMLCanvasElement {
    let canvas = this.bitmaps.get(grid);
    if (!canvas) {
      canvas = document.createElement('canvas');
      canvas.width = grid.width;
      canvas.height = grid.height;
      const target = canvas.getContext('2d')!;
      const image = target.createImageData(grid.width, grid.height);
      heatPixels(grid, colour, image.data);
      target.putImageData(image, 0, 0);
      this.bitmaps.set(grid, canvas);
    }
    return canvas;
  }
}
