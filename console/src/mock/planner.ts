import { BOXES, WORLD } from './world';

const CELL = 0.2;
const CLEARANCE = 0.36;
const COLS = Math.round((WORLD.maxX - WORLD.minX) / CELL);
const ROWS = Math.round((WORLD.maxY - WORLD.minY) / CELL);

export interface Waypoint {
  x: number;
  y: number;
}

const blocked = (() => {
  const grid = new Uint8Array(COLS * ROWS);
  for (let r = 0; r < ROWS; r++) {
    for (let c = 0; c < COLS; c++) {
      const x = WORLD.minX + (c + 0.5) * CELL;
      const y = WORLD.minY + (r + 0.5) * CELL;
      const hit = BOXES.some((b) => {
        const dx = Math.max(b.x0 - x, 0, x - b.x1);
        const dy = Math.max(b.y0 - y, 0, y - b.y1);
        return Math.hypot(dx, dy) < CLEARANCE;
      });
      if (hit) grid[r * COLS + c] = 1;
    }
  }
  return grid;
})();

const cellOf = (p: Waypoint): [number, number] => [
  Math.min(COLS - 1, Math.max(0, Math.floor((p.x - WORLD.minX) / CELL))),
  Math.min(ROWS - 1, Math.max(0, Math.floor((p.y - WORLD.minY) / CELL))),
];

const centre = (i: number): Waypoint => ({
  x: WORLD.minX + ((i % COLS) + 0.5) * CELL,
  y: WORLD.minY + (Math.floor(i / COLS) + 0.5) * CELL,
});

export function isFree(p: Waypoint): boolean {
  const [c, r] = cellOf(p);
  return !blocked[r * COLS + c];
}

function clearLine(a: Waypoint, b: Waypoint): boolean {
  const steps = Math.ceil(Math.hypot(b.x - a.x, b.y - a.y) / (CELL / 2));
  for (let i = 0; i <= steps; i++) {
    const t = steps ? i / steps : 0;
    if (!isFree({ x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t })) return false;
  }
  return true;
}

/** A* over a coarse grid followed by line-of-sight shortcutting. Null when unreachable. */
export function planPath(from: Waypoint, to: Waypoint): Waypoint[] | null {
  const [sc, sr] = cellOf(from);
  const [gc, gr] = cellOf(to);
  const start = sr * COLS + sc;
  const goal = gr * COLS + gc;
  const cost = new Float64Array(COLS * ROWS).fill(Infinity);
  const parent = new Int32Array(COLS * ROWS).fill(-1);
  const open = new Map<number, number>([[start, 0]]);
  cost[start] = 0;

  while (open.size) {
    let current = -1;
    let best = Infinity;
    for (const [i, f] of open) {
      if (f < best) {
        best = f;
        current = i;
      }
    }
    open.delete(current);
    if (current === goal) break;
    const c = current % COLS;
    const r = Math.floor(current / COLS);
    for (let dr = -1; dr <= 1; dr++) {
      for (let dc = -1; dc <= 1; dc++) {
        const nc = c + dc;
        const nr = r + dr;
        if ((!dr && !dc) || nc < 0 || nr < 0 || nc >= COLS || nr >= ROWS) continue;
        const next = nr * COLS + nc;
        if (blocked[next] && next !== goal) continue;
        const g = cost[current]! + Math.hypot(dr, dc);
        if (g >= cost[next]!) continue;
        cost[next] = g;
        parent[next] = current;
        open.set(next, g + Math.hypot(nc - gc, nr - gr));
      }
    }
  }
  if (start !== goal && parent[goal] === -1) return null;

  const cells: Waypoint[] = [];
  for (let i = goal; i !== start && i !== -1; i = parent[i]!) cells.push(centre(i));
  cells.reverse();
  cells.pop();
  const raw = [from, ...cells, to];

  const out: Waypoint[] = [from];
  let anchor = 0;
  while (anchor < raw.length - 1) {
    let next = raw.length - 1;
    while (next > anchor + 1 && !clearLine(raw[anchor]!, raw[next]!)) next--;
    out.push(raw[next]!);
    anchor = next;
  }
  return out;
}

export function pathLength(path: readonly Waypoint[]): number {
  let total = 0;
  for (let i = 1; i < path.length; i++) {
    total += Math.hypot(path[i]!.x - path[i - 1]!.x, path[i]!.y - path[i - 1]!.y);
  }
  return total;
}
