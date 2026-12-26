import { missionState } from '../model/format';
import type { Grid } from '../model/grid';
import type { World } from '../model/session';
import { compose, invert, type Pose2 } from '../model/tf';
import type { Size } from '../model/view';
import { HISTORY_S, motions, project, spans, type EngineeringFeed, type Pixel } from './feed';

export const COLOURS = {
  lidar: '#ff7a70',
  candidate: '#5b9dff',
  chosen: '#3dd6c6',
  path: '#f5b74a',
  person: '#f58ad8',
  sign: '#f5b74a',
  text: '#e8eef4',
  muted: '#98a6b6',
  line: 'rgba(130,160,190,0.14)',
} as const;

const TONES: Record<string, string> = {
  neutral: '#5f6e7e',
  active: '#5b9dff',
  explore: '#a99bff',
  warn: '#f5b74a',
  good: '#5fd38d',
  bad: '#ff8a84',
};
const FONT = '"Inter Variable", system-ui, sans-serif';
/** m: the robot's outline as Nav2 knows it, without the margin. */
const HALF = { length: 0.26, width: 0.23 };
/** m from the robot to the nearer edge of the picture. */
const RADIUS = 3.4;
const PERSON = { height: 1.75, half: 0.28 };

type Ctx = CanvasRenderingContext2D;

/** Nav2's costs as a picture: nothing where it is free, hot where the robot would touch. */
export function costColour(value: number): [number, number, number, number] {
  if (value <= 0) return [0, 0, 0, 0];
  if (value >= 100) return [255, 94, 141, 235];
  if (value >= 99) return [196, 74, 190, 190];
  const k = value / 98;
  return [Math.round(70 + 90 * k), Math.round(66 + 6 * k), Math.round(150 + 45 * k), 25 + 125 * k];
}

/** The robot in the middle, looking up. */
export class Surroundings {
  private readonly bitmap = document.createElement('canvas');
  private painted = -1;

  draw(ctx: Ctx, size: Size, world: World, feed: EngineeringFeed): void {
    ctx.fillStyle = '#0b1016';
    ctx.fillRect(0, 0, size.width, size.height);
    const scale = Math.min(size.width, size.height) / 2 / RADIUS;
    const centre = { u: size.width / 2, v: size.height * 0.58 };
    /** Ahead is up, left is left. */
    const at = (x: number, y: number): Pixel => ({
      u: centre.u - y * scale,
      v: centre.v - x * scale,
    });
    this.rings(ctx, scale, centre);

    const from = (frame: string): Pose2 | null => {
      const pose = world.tf.lookup(frame, 'base_footprint');
      return pose && invert(pose);
    };
    const inMap = from('map');
    const { view, costmap } = feed;

    if (costmap) {
      const pose = from(costmap.frame);
      if (pose) this.costs(ctx, costmap.grid, feed.costmapVersion, pose, scale, centre);
    }
    const seen = (pose: Pose2, x: number, y: number) => {
      const p = compose(pose, { x, y, yaw: 0 });
      return at(p.x, p.y);
    };
    if (inMap && world.path.length > 1) {
      ctx.strokeStyle = COLOURS.path;
      ctx.lineWidth = 3;
      ctx.setLineDash([9, 7]);
      line(
        ctx,
        world.path.map(({ x, y }) => seen(inMap, x, y)),
      );
      ctx.setLineDash([]);
    }
    const local = view && from(view.header.frame_id);
    if (view && local) {
      ctx.lineCap = ctx.lineJoin = 'round';
      ctx.strokeStyle = COLOURS.candidate;
      ctx.globalAlpha = 0.34;
      ctx.lineWidth = 1.2;
      for (const motion of motions(view.candidates, view.points)) {
        line(
          ctx,
          motion.map(([x, y]) => seen(local, x, y)),
        );
      }
      ctx.globalAlpha = 1;
      const [chosen] = motions(view.chosen, view.chosen.length / 2);
      if (chosen) {
        ctx.strokeStyle = COLOURS.chosen;
        ctx.lineWidth = 4;
        line(
          ctx,
          chosen.map(([x, y]) => seen(local, x, y)),
        );
      }
    }
    if (inMap) {
      ctx.fillStyle = COLOURS.lidar;
      for (const { x, y } of world.scan) {
        const { u, v } = seen(inMap, x, y);
        ctx.fillRect(u - 1.5, v - 1.5, 3, 3);
      }
      for (const person of world.people) {
        const p = seen(inMap, person.x, person.y);
        const soon = seen(inMap, person.x + person.vx, person.y + person.vy);
        ctx.strokeStyle = COLOURS.person;
        ctx.lineWidth = 2;
        ctx.setLineDash(person.seen ? [] : [4, 4]);
        circle(ctx, p, 0.28 * scale);
        ctx.setLineDash([]);
        line(ctx, [p, soon]);
        text(ctx, `person ${person.id}`, { u: p.u + 0.34 * scale, v: p.v }, COLOURS.person);
      }
    }
    this.robot(ctx, scale, centre);
  }

  private rings(ctx: Ctx, scale: number, centre: Pixel): void {
    ctx.strokeStyle = COLOURS.line;
    ctx.lineWidth = 1;
    for (const metres of [1, 2, 3, 4, 5]) {
      circle(ctx, centre, metres * scale);
      const label = {
        u: centre.u + metres * scale * 0.71 + 4,
        v: centre.v + metres * scale * 0.71,
      };
      text(ctx, `${metres} m`, label, COLOURS.muted, 11);
    }
  }

  private costs(
    ctx: Ctx,
    grid: Grid,
    version: number,
    pose: Pose2,
    scale: number,
    centre: Pixel,
  ): void {
    if (version !== this.painted) {
      this.painted = version;
      this.bitmap.width = grid.width;
      this.bitmap.height = grid.height;
      const image = new ImageData(grid.width, grid.height);
      grid.cells.forEach((value, i) => {
        image.data.set(costColour(value), i * 4);
      });
      this.bitmap.getContext('2d')!.putImageData(image, 0, 0);
    }
    const corner = compose(pose, grid.origin);
    const c = Math.cos(corner.yaw) * grid.resolution * scale;
    const s = Math.sin(corner.yaw) * grid.resolution * scale;
    ctx.save();
    // Column i goes along the grid's x, row j along its y; on the picture x is up and y is left.
    ctx.transform(-s, -c, -c, s, centre.u - corner.y * scale, centre.v - corner.x * scale);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(this.bitmap, 0, 0);
    ctx.restore();
  }

  private robot(ctx: Ctx, scale: number, { u, v }: Pixel): void {
    ctx.fillStyle = 'rgba(61,214,198,0.16)';
    ctx.strokeStyle = COLOURS.chosen;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.roundRect(
      u - HALF.width * scale,
      v - HALF.length * scale,
      2 * HALF.width * scale,
      2 * HALF.length * scale,
      6,
    );
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = COLOURS.chosen;
    ctx.beginPath();
    ctx.moveTo(u, v - 0.17 * scale);
    ctx.lineTo(u + 0.1 * scale, v + 0.08 * scale);
    ctx.lineTo(u - 0.1 * scale, v + 0.08 * scale);
    ctx.fill();
  }
}

/** The camera's picture with the signs it reads and the people the robot keeps track of. */
export function drawCamera(
  ctx: Ctx,
  size: Size,
  image: ImageBitmap | null,
  world: World,
  feed: EngineeringFeed,
): void {
  ctx.fillStyle = '#05070a';
  ctx.fillRect(0, 0, size.width, size.height);
  if (!image) return;
  const scale = Math.min(size.width / image.width, size.height / image.height);
  ctx.save();
  ctx.translate((size.width - image.width * scale) / 2, (size.height - image.height * scale) / 2);
  ctx.beginPath();
  ctx.rect(0, 0, image.width * scale, image.height * scale);
  ctx.clip();
  ctx.drawImage(image, 0, 0, image.width * scale, image.height * scale);

  for (const { id, corners } of feed.tags) {
    const points = corners.map(({ x, y }) => ({ u: x * scale, v: y * scale }));
    ctx.strokeStyle = COLOURS.sign;
    ctx.lineWidth = 2.5;
    line(ctx, [...points, points[0]!]);
    const below = Math.max(...points.map((p) => p.v)) + 12;
    text(ctx, `sign ${id}`, { u: Math.min(...points.map((p) => p.u)), v: below }, COLOURS.sign);
  }
  const robot = world.robot();
  const matrix = feed.view?.projection;
  if (robot && matrix) {
    const base = invert(robot);
    for (const person of world.people) {
      const p = compose(base, { x: person.x, y: person.y, yaw: 0 });
      const range = Math.hypot(p.x, p.y);
      const [sx, sy] = [(-p.y / range) * PERSON.half, (p.x / range) * PERSON.half];
      const corners = [
        project(matrix, p.x + sx, p.y + sy, PERSON.height),
        project(matrix, p.x - sx, p.y - sy, PERSON.height),
        project(matrix, p.x - sx, p.y - sy, 0),
        project(matrix, p.x + sx, p.y + sy, 0),
      ];
      if (p.x < 0.4 || corners.some((corner) => corner === null)) continue;
      const box = corners.map((corner) => ({ u: corner!.u * scale, v: corner!.v * scale }));
      ctx.strokeStyle = COLOURS.person;
      ctx.lineWidth = 2;
      ctx.setLineDash(person.seen ? [] : [5, 4]);
      line(ctx, [...box, box[0]!]);
      ctx.setLineDash([]);
      const top = Math.max(14, Math.min(...box.map((c) => c.v)) - 10);
      const label = `person ${person.id}, ${range.toFixed(1)} m`;
      text(
        ctx,
        label,
        { u: Math.max(6, Math.min(...box.map((c) => c.u))), v: top },
        COLOURS.person,
      );
    }
  }
  ctx.restore();
}

/** Mission states and the speed asked for against the speed let through, on one time axis. */
export function drawTimeline(ctx: Ctx, size: Size, feed: EngineeringFeed): void {
  ctx.clearRect(0, 0, size.width, size.height);
  const { history } = feed;
  const plot = { left: 58, right: size.width - 12, top: 40, bottom: size.height - 20 };
  const now = history[history.length - 1]?.t ?? 0;
  const x = (t: number) => plot.right - ((now - t) / HISTORY_S) * (plot.right - plot.left);
  const y = (v: number) => plot.bottom - ((v + 0.15) / 0.8) * (plot.bottom - plot.top);

  for (const speed of [0, 0.3, 0.6]) {
    ctx.strokeStyle = COLOURS.line;
    ctx.lineWidth = 1;
    line(ctx, [
      { u: plot.left, v: y(speed) },
      { u: plot.right, v: y(speed) },
    ]);
    text(ctx, `${speed.toFixed(1)} m/s`, { u: 8, v: y(speed) }, COLOURS.muted, 11);
  }
  text(ctx, `${HISTORY_S} s ago`, { u: plot.left, v: size.height - 8 }, COLOURS.muted, 11);
  text(ctx, 'now', { u: plot.right - 22, v: size.height - 8 }, COLOURS.muted, 11);

  for (const { state, from, to } of spans(history)) {
    if (state === null) continue;
    const { label, tone } = missionState(state);
    const [a, b] = [x(from), x(to)];
    ctx.fillStyle = TONES[tone] ?? TONES.neutral!;
    ctx.fillRect(a, 22, Math.max(2, b - a - 1), 5);
    ctx.globalAlpha = 0.07;
    ctx.fillRect(a, 27, Math.max(2, b - a - 1), plot.bottom - 27);
    ctx.globalAlpha = 1;
    ctx.font = `600 12px ${FONT}`;
    if (ctx.measureText(label).width < b - a - 4) {
      text(ctx, label, { u: a, v: 11 }, TONES[tone] ?? COLOURS.text, 12);
    }
  }
  const curve = (pick: 'wanted' | 'sent', colour: string, width: number) => {
    ctx.strokeStyle = colour;
    ctx.lineWidth = width;
    ctx.lineJoin = 'round';
    line(
      ctx,
      history.map((sample) => ({ u: x(sample.t), v: y(sample[pick]) })),
    );
  };
  curve('wanted', COLOURS.candidate, 1.5);
  curve('sent', COLOURS.chosen, 2.5);
}

function line(ctx: Ctx, points: Pixel[]): void {
  ctx.beginPath();
  for (const { u, v } of points) ctx.lineTo(u, v);
  ctx.stroke();
}

function circle(ctx: Ctx, { u, v }: Pixel, radius: number): void {
  ctx.beginPath();
  ctx.arc(u, v, radius, 0, Math.PI * 2);
  ctx.stroke();
}

function text(ctx: Ctx, words: string, { u, v }: Pixel, colour: string, size = 12): void {
  ctx.font = `600 ${size}px ${FONT}`;
  ctx.textAlign = 'left';
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 3;
  ctx.lineJoin = 'round';
  ctx.strokeStyle = 'rgba(8,12,17,0.85)';
  ctx.strokeText(words, u, v);
  ctx.fillStyle = colour;
  ctx.fillText(words, u, v);
}
