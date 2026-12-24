/** A made-up 24 x 16 m warehouse for the simulated data source. */

export type Material = 'wall' | 'rack' | 'crate' | 'table';

export interface Box {
  x0: number;
  y0: number;
  x1: number;
  y1: number;
  material: Material;
}

export interface Sign {
  name: string;
  /** Where the sign hangs. */
  x: number;
  y: number;
  /** Where the robot stands to be at the place. */
  stand: { x: number; y: number; yaw: number };
  label: string;
}

export const WORLD = { minX: -12, minY: -8, maxX: 12, maxY: 8 };
export const RESOLUTION = 0.04;

const box = (x0: number, y0: number, x1: number, y1: number, material: Material): Box => ({
  x0,
  y0,
  x1,
  y1,
  material,
});

const rackRows = [4.6, 2.0, -0.6, -3.2].flatMap((y) => [
  box(-8.4, y - 0.4, -3.8, y + 0.4, 'rack'),
  box(-2.2, y - 0.4, 2.6, y + 0.4, 'rack'),
]);

export const BOXES: readonly Box[] = [
  box(-12, -8, 12, -7.84, 'wall'),
  box(-12, 7.84, 12, 8, 'wall'),
  box(-12, -7.84, -11.84, 7.84, 'wall'),
  box(11.84, -7.84, 12, 7.84, 'wall'),
  ...rackRows,
  // Office, with a door in its lower wall.
  box(5.6, 3.4, 8.2, 3.56, 'wall'),
  box(9.6, 3.4, 11.84, 3.56, 'wall'),
  box(5.6, 3.56, 5.76, 7.84, 'wall'),
  box(9.8, 5.6, 11.2, 6.4, 'table'),
  // Packing area.
  box(5.0, 0.2, 8.0, 1.0, 'table'),
  box(5.0, -2.2, 8.0, -1.4, 'table'),
  // Loading bay.
  box(5.4, -5.6, 6.6, -4.6, 'crate'),
  box(7.4, -6.9, 8.4, -5.9, 'crate'),
  box(9.6, -3.6, 10.4, -2.8, 'crate'),
  // Charging corner divider and clutter.
  box(-8.2, -7.84, -8.04, -5.8, 'wall'),
  box(0.4, -5.9, 1.3, -5.0, 'crate'),
  box(-5.6, -5.4, -5.0, -4.8, 'crate'),
  box(3.6, 2.6, 4.2, 3.2, 'crate'),
];

export const SIGNS: readonly Sign[] = [
  {
    name: 'charging station',
    label: 'CHG',
    x: -11.8,
    y: -6.4,
    stand: { x: -10.6, y: -6.4, yaw: Math.PI },
  },
  { name: 'area A', label: 'A', x: -11.8, y: 3.3, stand: { x: -10.4, y: 3.3, yaw: Math.PI } },
  { name: 'area B', label: 'B', x: 2.0, y: 7.82, stand: { x: 2.0, y: 6.4, yaw: Math.PI / 2 } },
  { name: 'area C', label: 'C', x: 11.8, y: -5.6, stand: { x: 10.5, y: -5.6, yaw: 0 } },
  { name: 'area D', label: 'D', x: 11.8, y: 1.6, stand: { x: 10.4, y: 1.6, yaw: 0 } },
];

export const HOME = { x: -10.6, y: -6.4, yaw: 0 };

/** Waypoints that together let the lidar see the whole building. */
export const TOUR: readonly { x: number; y: number }[] = [
  { x: -9.6, y: -4.6 },
  { x: -9.9, y: 0.7 },
  { x: -10.2, y: 3.3 },
  { x: -9.6, y: 6.2 },
  { x: -3.0, y: 6.2 },
  { x: -3.0, y: 0.7 },
  { x: 1.6, y: 0.7 },
  { x: 4.0, y: 1.8 },
  { x: 2.0, y: 6.2 },
  { x: 4.4, y: 4.4 },
  { x: 9.0, y: 2.4 },
  { x: 10.2, y: 1.6 },
  { x: 8.9, y: 2.6 },
  { x: 8.9, y: 5.0 },
  { x: 7.2, y: 6.6 },
  { x: 8.9, y: 2.6 },
  { x: 10.2, y: -1.0 },
  { x: 10.2, y: -5.6 },
  { x: 3.6, y: -4.4 },
  { x: -3.0, y: -4.6 },
  { x: -3.0, y: -1.9 },
  { x: -6.6, y: -1.9 },
];

export interface Segment {
  ax: number;
  ay: number;
  bx: number;
  by: number;
  material: Material;
}

export const SEGMENTS: readonly Segment[] = BOXES.flatMap(({ x0, y0, x1, y1, material }) => [
  { ax: x0, ay: y0, bx: x1, by: y0, material },
  { ax: x1, ay: y0, bx: x1, by: y1, material },
  { ax: x1, ay: y1, bx: x0, by: y1, material },
  { ax: x0, ay: y1, bx: x0, by: y0, material },
]);

export interface Circle {
  x: number;
  y: number;
  r: number;
}

/** Distance along a ray to a segment, or Infinity. */
export function raySegment(ox: number, oy: number, dx: number, dy: number, s: Segment): number {
  const ex = s.bx - s.ax;
  const ey = s.by - s.ay;
  const det = dx * ey - dy * ex;
  if (Math.abs(det) < 1e-12) return Infinity;
  const t = ((s.ax - ox) * ey - (s.ay - oy) * ex) / det;
  const u = ((s.ax - ox) * dy - (s.ay - oy) * dx) / det;
  return t >= 0 && u >= 0 && u <= 1 ? t : Infinity;
}

export function rayCircle(ox: number, oy: number, dx: number, dy: number, c: Circle): number {
  const fx = c.x - ox;
  const fy = c.y - oy;
  const along = fx * dx + fy * dy;
  const off2 = fx * fx + fy * fy - along * along;
  if (off2 > c.r * c.r) return Infinity;
  const t = along - Math.sqrt(c.r * c.r - off2);
  return t >= 0 ? t : Infinity;
}

export function castRay(
  ox: number,
  oy: number,
  angle: number,
  maxRange: number,
  circles: readonly Circle[] = [],
): number {
  const dx = Math.cos(angle);
  const dy = Math.sin(angle);
  let best = Infinity;
  for (const s of SEGMENTS) best = Math.min(best, raySegment(ox, oy, dx, dy, s));
  for (const c of circles) best = Math.min(best, rayCircle(ox, oy, dx, dy, c));
  return best <= maxRange ? best : Infinity;
}

/** Two people walking fixed routes. */
export function peopleAt(t: number): Circle[] {
  const bounce = (from: number, to: number, speed: number, phase: number) => {
    const span = to - from;
    const d = (t * speed + phase) % (2 * span);
    return from + (d <= span ? d : 2 * span - d);
  };
  return [
    { x: bounce(-7.5, 1.5, 0.6, 3), y: -1.9, r: 0.22 },
    { x: 4.3, y: bounce(-3.6, 2.0, 0.45, 1), r: 0.22 },
  ];
}
