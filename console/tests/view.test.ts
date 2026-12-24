import { describe, expect, it } from 'vitest';
import {
  fitBounds,
  MAX_SCALE,
  pan,
  scaleBar,
  screenToWorld,
  worldToScreen,
  zoomAt,
  type View,
} from '../src/model/view';

const size = { width: 800, height: 600 };
const view: View = { cx: 2, cy: -1, scale: 50 };

describe('map view transforms', () => {
  it('puts the view centre in the middle with y pointing up', () => {
    expect(worldToScreen(view, size, { x: 2, y: -1 })).toEqual({ x: 400, y: 300 });
    expect(worldToScreen(view, size, { x: 3, y: 0 })).toEqual({ x: 450, y: 250 });
  });

  it('round-trips between screen and world', () => {
    const p = { x: -3.25, y: 4.5 };
    const back = screenToWorld(view, size, worldToScreen(view, size, p));
    expect(back.x).toBeCloseTo(p.x);
    expect(back.y).toBeCloseTo(p.y);
  });

  it('drags the world with the pointer', () => {
    const moved = pan(view, 100, 50);
    expect(worldToScreen(moved, size, { x: 2, y: -1 })).toEqual({ x: 500, y: 350 });
  });

  it('keeps the point under the cursor still while zooming, and clamps', () => {
    const anchor = { x: 640, y: 120 };
    const world = screenToWorld(view, size, anchor);
    const zoomed = zoomAt(view, size, anchor, 2);
    expect(worldToScreen(zoomed, size, world).x).toBeCloseTo(anchor.x);
    expect(worldToScreen(zoomed, size, world).y).toBeCloseTo(anchor.y);
    expect(zoomAt(view, size, anchor, 1000).scale).toBe(MAX_SCALE);
  });

  it('fits bounds inside the padding', () => {
    const fitted = fitBounds({ minX: -12, minY: -8, maxX: 12, maxY: 8 }, size, { x: 40, y: 40 });
    expect(fitted).toEqual({ cx: 0, cy: 0, scale: 30 });
  });

  it('picks round scale-bar lengths', () => {
    expect(scaleBar(50)).toEqual({ metres: 1, pixels: 50 });
    expect(scaleBar(20)).toEqual({ metres: 2, pixels: 40 });
    expect(scaleBar(300).metres).toBeCloseTo(0.2);
  });
});
