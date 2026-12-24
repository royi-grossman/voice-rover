import type { Bounds } from './grid';

/** World is metres with y up; screen is CSS pixels with y down. */
export interface View {
  /** World point shown at the centre of the canvas. */
  cx: number;
  cy: number;
  /** Pixels per metre. */
  scale: number;
}

export interface Size {
  width: number;
  height: number;
}

export interface Point {
  x: number;
  y: number;
}

export const MIN_SCALE = 8;
export const MAX_SCALE = 400;

export const clampScale = (scale: number): number =>
  Math.min(MAX_SCALE, Math.max(MIN_SCALE, scale));

export const worldToScreen = (view: View, size: Size, p: Point): Point => ({
  x: size.width / 2 + (p.x - view.cx) * view.scale,
  y: size.height / 2 - (p.y - view.cy) * view.scale,
});

export const screenToWorld = (view: View, size: Size, p: Point): Point => ({
  x: view.cx + (p.x - size.width / 2) / view.scale,
  y: view.cy - (p.y - size.height / 2) / view.scale,
});

export const pan = (view: View, dxPixels: number, dyPixels: number): View => ({
  ...view,
  cx: view.cx - dxPixels / view.scale,
  cy: view.cy + dyPixels / view.scale,
});

/** Zooms while keeping the world point under `anchor` fixed on screen. */
export function zoomAt(view: View, size: Size, anchor: Point, factor: number): View {
  const scale = clampScale(view.scale * factor);
  const world = screenToWorld(view, size, anchor);
  return {
    scale,
    cx: world.x - (anchor.x - size.width / 2) / scale,
    cy: world.y + (anchor.y - size.height / 2) / scale,
  };
}

export function fitBounds(bounds: Bounds, size: Size, padding: Point = { x: 32, y: 32 }): View {
  const w = Math.max(bounds.maxX - bounds.minX, 1);
  const h = Math.max(bounds.maxY - bounds.minY, 1);
  const scale = Math.min(
    Math.max(size.width - 2 * padding.x, 1) / w,
    Math.max(size.height - 2 * padding.y, 1) / h,
  );
  return {
    cx: (bounds.minX + bounds.maxX) / 2,
    cy: (bounds.minY + bounds.maxY) / 2,
    scale: clampScale(scale),
  };
}

/** A round scale-bar length (1, 2 or 5 times a power of ten) close to `targetPixels`. */
export function scaleBar(scale: number, targetPixels = 90): { metres: number; pixels: number } {
  const raw = targetPixels / scale;
  const magnitude = 10 ** Math.floor(Math.log10(raw));
  const unit = [5, 2, 1].find((u) => u * magnitude <= raw) ?? 1;
  const metres = unit * magnitude;
  return { metres, pixels: metres * scale };
}
