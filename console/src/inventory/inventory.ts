import type { Point } from '../model/view';

export interface Item {
  name: string;
  x: number;
  y: number;
  /** For example "2 metres from area B"; empty when no place is known. */
  where: string;
  /** Seconds since 1970. */
  seen: number;
  sightings: number;
}

export function parseInventory(text: string): Item[] {
  try {
    const list = JSON.parse(text) as unknown;
    if (!Array.isArray(list)) return [];
    return (list as (Item | null)[]).filter(
      (i): i is Item => typeof i?.name === 'string' && Number.isFinite(i.x + i.y),
    );
  } catch {
    return [];
  }
}

const quoted = (value: string | number): string => `"${String(value).replaceAll('"', '""')}"`;

export function toCsv(items: Item[]): string {
  const rows = items.map((i) =>
    [i.name, i.x, i.y, i.where, new Date(i.seen * 1000).toISOString(), i.sightings]
      .map(quoted)
      .join(','),
  );
  return ['item,x_m,y_m,where,last_seen,sightings', ...rows, ''].join('\n');
}

export function drawItems(
  ctx: CanvasRenderingContext2D,
  items: Item[],
  at: (p: Point) => Point,
  found = '',
): void {
  ctx.save();
  ctx.font = '600 10px "Inter Variable", system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'top';
  for (const item of items) {
    const p = at(item);
    ctx.fillStyle = '#6ee7a0';
    ctx.fillRect(p.x - 4, p.y - 4, 8, 8);
    ctx.fillText(item.name, p.x, p.y + 6);
    if (item.name === found) {
      ctx.strokeStyle = '#6ee7a0';
      ctx.lineWidth = 3;
      for (const radius of [13, 21]) {
        ctx.beginPath();
        ctx.arc(p.x, p.y, radius, 0, 2 * Math.PI);
        ctx.stroke();
      }
    }
  }
  ctx.restore();
}
