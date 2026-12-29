import {
  anyInside,
  boxEdges,
  HISTORY_S,
  project,
  spans,
  type ArmFeed,
  type Pixel,
} from '../model/arm';
import type { ArmView, Vector3 } from '../ros/types';
import type { Size } from '../model/view';

export const ARM_COLOURS = {
  tag: '#f5b74a',
  path: '#3dd6c6',
  target: '#5fd38d',
  arm: '#e8eef4',
  body: '#33404f',
  line: 'rgba(130,160,190,0.16)',
  muted: '#98a6b6',
} as const;

const FONT = '"Inter Variable", system-ui, sans-serif';
const STAGE_TINTS: Record<string, string> = {
  looking: '#a99bff',
  approaching: '#8ab4ff',
  gripping: '#3dd6c6',
  placing: '#5fd38d',
  folding: '#f5b74a',
};
/** m, side view: what is visible along the floor and above it. */
const SIDE = { minX: -0.4, maxX: 0.95, minZ: -0.06, maxZ: 1.25 };
/** m: the robot's body, from rover.urdf.xacro. */
const BODY = { front: 0.285, rear: -0.285, bottom: 0.045, top: 0.335, wheel: 0.075 };
/** The slot between the two halves of the body that the lidars look out of, and what is inside it. */
const SLOT = { bottom: 0.225, top: 0.295, inside: 0.2 };
/** The mast with the camera, from sensors.xacro. */
const MAST = { x: 0.025, half: 0.025, top: 1.1, head: 0.085, axis: 1.15 };
/** m between the finger pads: what the gap axis shows. */
const GAP = { min: 0.04, max: 0.13 };

type Ctx = CanvasRenderingContext2D;

function polyline(ctx: Ctx, points: Pixel[]): void {
  ctx.beginPath();
  for (const { u, v } of points) ctx.lineTo(u, v);
  ctx.stroke();
}

/** Text on a dark plate, kept inside the picture. */
function label(ctx: Ctx, size: Size, text: string, at: Pixel, colour: string): void {
  ctx.font = `600 12px ${FONT}`;
  const width = ctx.measureText(text).width + 12;
  const x = Math.min(Math.max(at.u, 2), size.width - width - 2);
  const y = Math.min(Math.max(at.v, 2), size.height - 22);
  ctx.fillStyle = 'rgba(10,14,19,0.82)';
  ctx.beginPath();
  ctx.roundRect(x, y, width, 20, 5);
  ctx.fill();
  ctx.fillStyle = colour;
  ctx.textBaseline = 'middle';
  ctx.textAlign = 'left';
  ctx.fillText(text, x + 6, y + 10.5);
}

/** The name of something, above or below all its points. */
function named(ctx: Ctx, size: Size, text: string, points: Pixel[], side: 'above' | 'below'): void {
  const heights = points.map((p) => p.v);
  const v = side === 'above' ? Math.min(...heights) - 26 : Math.max(...heights) + 6;
  label(ctx, size, text, { u: Math.min(...points.map((p) => p.u)), v }, ARM_COLOURS.tag);
}

function dot(ctx: Ctx, { u, v }: Pixel, radius: number, colour: string): void {
  ctx.fillStyle = colour;
  ctx.beginPath();
  ctx.arc(u, v, radius, 0, Math.PI * 2);
  ctx.fill();
}

/** The camera's picture with what the robot recognises in it and where the hand is going. */
export function drawCamera(ctx: Ctx, size: Size, image: ImageBitmap | null, feed: ArmFeed): void {
  ctx.fillStyle = '#05070a';
  ctx.fillRect(0, 0, size.width, size.height);
  if (!image) return;
  const scale = Math.min(size.width / image.width, size.height / image.height);
  const left = (size.width - image.width * scale) / 2;
  const top = (size.height - image.height * scale) / 2;
  const shown = { width: image.width * scale, height: image.height * scale };
  const at = ({ u, v }: Pixel): Pixel => ({ u: u * scale, v: v * scale });
  ctx.save();
  ctx.translate(left, top);
  ctx.beginPath();
  ctx.rect(0, 0, shown.width, shown.height);
  ctx.clip();
  ctx.drawImage(image, 0, 0, shown.width, shown.height);

  const { view } = feed;
  const names = new Map(view?.tag_ids.map((id, i) => [id, view.tag_names[i]!]));
  ctx.strokeStyle = ARM_COLOURS.tag;
  ctx.lineWidth = 1.5;
  for (const { id, corners } of feed.tags) {
    const points = corners.map(({ x, y }) => at({ u: x, v: y }));
    polyline(ctx, [...points, points[0]!]);
    named(ctx, shown, names.get(id) ?? `sign ${id}`, points, 'below');
  }
  view?.boxes.forEach((pose, i) => {
    const edges = boxEdges(view, pose).map((edge) => edge.map(at));
    if (!anyInside(edges.flat(), shown)) return;
    ctx.strokeStyle = ARM_COLOURS.tag;
    ctx.lineWidth = view.box_names[i] === view.item ? 3 : 1.5;
    for (const edge of edges) polyline(ctx, edge);
    named(ctx, shown, view.box_names[i]!, edges.flat(), 'above');
  });
  if (view) hand(ctx, view, at);
  ctx.restore();
}

function hand(ctx: Ctx, view: ArmView, at: (p: Pixel) => Pixel): void {
  const see = (point: Vector3): Pixel | null => {
    const pixel = project(view.projection, point);
    return pixel && at(pixel);
  };
  const way = view.path.map(see).filter((p) => p !== null);
  if (way.length > 1) {
    ctx.lineJoin = ctx.lineCap = 'round';
    ctx.strokeStyle = 'rgba(5,7,10,0.6)';
    ctx.lineWidth = 7;
    polyline(ctx, way);
    ctx.strokeStyle = ARM_COLOURS.path;
    ctx.lineWidth = 3;
    polyline(ctx, way);
    dot(ctx, way[way.length - 1]!, 5, ARM_COLOURS.path);
  }
  const target = view.target[0] && see(view.target[0]);
  if (target) {
    ctx.strokeStyle = ARM_COLOURS.target;
    ctx.lineWidth = 2.5;
    for (const [dx, dy] of [
      [-1, -1],
      [1, -1],
      [1, 1],
      [-1, 1],
    ] as const) {
      ctx.beginPath();
      ctx.moveTo(target.u + dx * 18, target.v + dy * 9);
      ctx.lineTo(target.u + dx * 18, target.v + dy * 18);
      ctx.lineTo(target.u + dx * 9, target.v + dy * 18);
      ctx.stroke();
    }
    dot(ctx, target, 3, ARM_COLOURS.target);
  }
  const tip = view.joints[view.joints.length - 1];
  const tipPixel = tip && see(tip);
  if (tipPixel) {
    dot(ctx, tipPixel, 7, 'rgba(5,7,10,0.6)');
    dot(ctx, tipPixel, 5, ARM_COLOURS.arm);
  }
}

/** The robot from its right-hand side: arm from the joint encoders, planned way, target. */
export function drawSide(ctx: Ctx, size: Size, view: ArmView | null, holding: string): void {
  ctx.clearRect(0, 0, size.width, size.height);
  const scale = Math.min(
    size.width / (SIDE.maxX - SIDE.minX),
    size.height / (SIDE.maxZ - SIDE.minZ),
  );
  const left = (size.width - (SIDE.maxX - SIDE.minX) * scale) / 2;
  const at = ({ x, z }: { x: number; z: number }): Pixel => ({
    u: left + (x - SIDE.minX) * scale,
    v: size.height - (z - SIDE.minZ) * scale,
  });
  const block = (x0: number, x1: number, z0: number, z1: number) => {
    const a = at({ x: x0, z: z1 });
    ctx.beginPath();
    ctx.roundRect(a.u, a.v, (x1 - x0) * scale, (z1 - z0) * scale, 3);
  };

  ctx.strokeStyle = ARM_COLOURS.line;
  ctx.lineWidth = 1;
  const floor = at({ x: 0, z: 0 }).v;
  polyline(ctx, [
    { u: 0, v: floor },
    { u: size.width, v: floor },
  ]);

  ctx.fillStyle = ARM_COLOURS.body;
  for (const [x0, x1, z0, z1] of [
    [BODY.rear, BODY.front, BODY.bottom, SLOT.bottom],
    [-SLOT.inside, SLOT.inside, SLOT.bottom, SLOT.top],
    [BODY.rear, BODY.front, SLOT.top, BODY.top],
    [MAST.x - MAST.half, MAST.x + MAST.half, BODY.top, MAST.top],
    [MAST.x - MAST.half, MAST.head + 0.025, MAST.axis - 0.022, MAST.axis + 0.022],
  ] as const) {
    block(x0, x1, z0, z1);
    ctx.fill();
  }
  dot(ctx, at({ x: 0, z: BODY.wheel }), BODY.wheel * scale, '#222c38');
  if (!view || view.joints.length < 4) return;
  const joints = view.joints.map(at);
  const pan = view.joints[0]!;
  block(pan.x - 0.045, pan.x + 0.045, BODY.top, pan.z);
  ctx.fillStyle = ARM_COLOURS.body;
  ctx.fill();

  const half = view.box_width / 2;
  const height = view.box_height;
  const target = view.target[0];
  if (target) {
    block(target.x - half, target.x + half, target.z - height / 2, target.z + height / 2);
    ctx.fillStyle = 'rgba(95,211,141,0.18)';
    ctx.fill();
    ctx.strokeStyle = ARM_COLOURS.target;
    ctx.lineWidth = 1.5;
    ctx.stroke();
    // What it stands on: its height follows from the box.
    const under = { x: target.x, z: target.z - height / 2 };
    ctx.strokeStyle = ARM_COLOURS.muted;
    ctx.lineWidth = 2;
    polyline(ctx, [at({ ...under, x: under.x - 0.1 }), at({ ...under, x: under.x + 0.25 })]);
  }
  if (view.path.length > 1) {
    ctx.setLineDash([5, 4]);
    ctx.strokeStyle = ARM_COLOURS.path;
    ctx.lineWidth = 2;
    polyline(ctx, view.path.map(at));
    ctx.setLineDash([]);
  }

  const tip = view.joints[3]!;
  if (holding) {
    block(tip.x - half, tip.x + half, tip.z - 0.08, tip.z - 0.08 + height);
    ctx.fillStyle = 'rgba(245,183,74,0.35)';
    ctx.fill();
    ctx.strokeStyle = ARM_COLOURS.tag;
    ctx.lineWidth = 1.5;
    ctx.stroke();
  }
  ctx.lineCap = ctx.lineJoin = 'round';
  ctx.strokeStyle = ARM_COLOURS.arm;
  ctx.lineWidth = Math.max(4, 0.035 * scale);
  polyline(ctx, joints.slice(0, 3));
  ctx.lineWidth = Math.max(2.5, 0.018 * scale);
  polyline(ctx, joints.slice(2));
  for (const joint of joints.slice(0, 3)) {
    dot(ctx, joint, Math.max(5, 0.032 * scale), ARM_COLOURS.arm);
    dot(ctx, joint, Math.max(2.5, 0.016 * scale), '#11171f');
  }
}

/** Finger gap over the last minute of simulated time, with the stage it belongs to. */
export function drawGap(ctx: Ctx, size: Size, feed: ArmFeed): void {
  ctx.clearRect(0, 0, size.width, size.height);
  const { history, view } = feed;
  const last = history[history.length - 1];
  const plot = { left: 40, right: size.width - 10, top: 26, bottom: size.height - 20 };
  const y = (gap: number) =>
    plot.bottom - ((gap - GAP.min) / (GAP.max - GAP.min)) * (plot.bottom - plot.top);
  const now = last?.t ?? 0;
  const x = (t: number) => plot.right - ((now - t) / HISTORY_S) * (plot.right - plot.left);

  ctx.font = `11px ${FONT}`;
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 1;
  for (const cm of [4, 8, 12]) {
    ctx.strokeStyle = ARM_COLOURS.line;
    polyline(ctx, [
      { u: plot.left, v: y(cm / 100) },
      { u: plot.right, v: y(cm / 100) },
    ]);
    ctx.fillStyle = ARM_COLOURS.muted;
    ctx.textAlign = 'right';
    ctx.fillText(`${cm} cm`, plot.left - 6, y(cm / 100));
  }
  ctx.textAlign = 'left';
  ctx.fillText(`${HISTORY_S} s ago`, plot.left, size.height - 8);
  ctx.textAlign = 'right';
  ctx.fillText('now', plot.right, size.height - 8);
  if (!last || !view) return;

  for (const { stage, from, to } of spans(history)) {
    if (!stage) continue;
    const [a, b] = [x(from), x(to)];
    ctx.fillStyle = STAGE_TINTS[stage] ?? ARM_COLOURS.muted;
    ctx.globalAlpha = 0.09;
    ctx.fillRect(a, plot.top, b - a, plot.bottom - plot.top);
    ctx.globalAlpha = 1;
    ctx.fillRect(a, plot.top - 3, Math.max(1, b - a - 1), 3);
    ctx.font = `600 11px ${FONT}`;
    ctx.textAlign = 'left';
    if (ctx.measureText(stage).width + 4 < b - a) ctx.fillText(stage, a, plot.top - 12);
  }

  ctx.setLineDash([4, 4]);
  ctx.strokeStyle = ARM_COLOURS.tag;
  polyline(ctx, [
    { u: plot.left, v: y(view.box_width) },
    { u: plot.right, v: y(view.box_width) },
  ]);
  ctx.setLineDash([]);
  ctx.fillStyle = ARM_COLOURS.tag;
  ctx.font = `600 11px ${FONT}`;
  ctx.textAlign = 'left';
  ctx.fillText('width of a box', plot.left + 4, y(view.box_width) + 10);
  ctx.strokeStyle = ARM_COLOURS.path;
  ctx.lineWidth = 2;
  ctx.lineJoin = 'round';
  polyline(
    ctx,
    history.map(({ t, gap }) => ({ u: x(t), v: y(gap) })),
  );
  dot(ctx, { u: x(last.t), v: y(last.gap) }, 3.5, ARM_COLOURS.path);
}
