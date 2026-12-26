import type { Point } from '../model/view';
import { ZoneKindCode, ZoneOp, type ZoneArray, type ZoneRequest } from '../ros/types';

export type ZoneKind = 'keepout' | 'slow';

export interface Zone {
  kind: ZoneKind;
  from: Point;
  to: Point;
}

export type Draft = Zone;

export const ZONE_COLOURS: Record<ZoneKind, string> = { keepout: '#ff4d5e', slow: '#f5d04a' };
const LABELS: Record<ZoneKind, string> = { keepout: 'KEEP OUT', slow: 'SLOW' };

const KINDS: Record<number, ZoneKind | undefined> = {
  [ZoneKindCode.KEEPOUT]: 'keepout',
  [ZoneKindCode.SLOW]: 'slow',
};

export const toZones = (msg: ZoneArray): Zone[] =>
  msg.zones.flatMap(({ kind, min, max }) => {
    const known = KINDS[kind];
    return known ? [{ kind: known, from: min, to: max }] : [];
  });

export const addRequest = ({ kind, from, to }: Zone): ZoneRequest => ({
  op: ZoneOp.ADD,
  zone: {
    kind: kind === 'keepout' ? ZoneKindCode.KEEPOUT : ZoneKindCode.SLOW,
    min: { ...from, z: 0 },
    max: { ...to, z: 0 },
  },
});

export function drawZones(
  ctx: CanvasRenderingContext2D,
  zones: Zone[],
  at: (p: Point) => Point,
): void {
  ctx.save();
  ctx.font = '700 11px "Inter Variable", system-ui, sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  for (const zone of zones) {
    const a = at(zone.from);
    const b = at(zone.to);
    const x = Math.min(a.x, b.x);
    const y = Math.min(a.y, b.y);
    const width = Math.abs(a.x - b.x);
    const height = Math.abs(a.y - b.y);
    const colour = ZONE_COLOURS[zone.kind];
    ctx.fillStyle = `${colour}30`;
    ctx.fillRect(x, y, width, height);
    ctx.strokeStyle = colour;
    ctx.lineWidth = 2;
    ctx.setLineDash(zone.kind === 'slow' ? [6, 4] : []);
    ctx.strokeRect(x, y, width, height);
    if (width > 64 && height > 16) {
      ctx.fillStyle = colour;
      ctx.fillText(LABELS[zone.kind], x + width / 2, y + height / 2);
    }
  }
  ctx.restore();
}
