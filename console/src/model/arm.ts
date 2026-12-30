import type { Transport } from '../ros/transport';
import type { ArmView, Pose, TagDetections, Vector3 } from '../ros/types';

/** Seconds of simulated time the history covers. */
export const HISTORY_S = 60;
/** The arm's view arrives ten times a second; detections older than this are not drawn. */
const TAGS_STALE_MS = 600;

export interface Pixel {
  u: number;
  v: number;
}

/** Where a point of the robot's frame is in the camera's image; null when behind the camera. */
export function project(projection: number[], { x, y, z }: Vector3): Pixel | null {
  const row = (i: number) =>
    projection[i]! * x + projection[i + 1]! * y + projection[i + 2]! * z + projection[i + 3]!;
  const w = row(8);
  return w > 0.05 ? { u: row(0) / w, v: row(4) / w } : null;
}

/** The twelve edges of a box in the camera's image, without those that reach behind the camera. */
export function boxEdges(view: ArmView, { position, orientation }: Pose): [Pixel, Pixel][] {
  const yaw = 2 * Math.atan2(orientation.z, orientation.w);
  const half = view.box_width / 2;
  const corner = (turn: number, up: number) => {
    const [a, b] = [Math.PI / 4 + (turn * Math.PI) / 2 + yaw, half * Math.SQRT2];
    return project(view.projection, {
      x: position.x + b * Math.cos(a),
      y: position.y + b * Math.sin(a),
      z: position.z + (up * view.box_height) / 2,
    });
  };
  const pairs = [0, 1, 2, 3].flatMap((i) => [
    [corner(i, -1), corner(i + 1, -1)],
    [corner(i, 1), corner(i + 1, 1)],
    [corner(i, -1), corner(i, 1)],
  ]);
  return pairs.filter((pair): pair is [Pixel, Pixel] => pair.every((pixel) => pixel !== null));
}

/** Whether any of the points is in a picture of this size. */
export function anyInside(points: Pixel[], size: { width: number; height: number }): boolean {
  return points.some(({ u, v }) => u >= 0 && v >= 0 && u <= size.width && v <= size.height);
}

/** Whether the arm is reaching for something that the camera cannot see from here. */
export function outOfSight(view: ArmView, image: { width: number; height: number }): boolean {
  const target = view.target[0];
  if (view.stage !== 'gripping' || !target) return false;
  const pixel = project(view.projection, target);
  if (!pixel) return true;
  const { u, v } = pixel;
  return u < 0 || v < 0 || u > image.width || v > image.height;
}

export interface Sample {
  /** Simulated time, s. */
  t: number;
  /** kPa in the suction cups. */
  vacuum: number;
  stage: string;
}

/** Appends to a history in place. Time running backwards means a new run: starts again. */
export function remember(history: Sample[], sample: Sample): void {
  const last = history[history.length - 1];
  if (last && sample.t < last.t) history.length = 0;
  else if (last?.t === sample.t) return;
  history.push(sample);
  const first = history.findIndex(({ t }) => t >= sample.t - HISTORY_S);
  if (first > 0) history.splice(0, first);
}

export interface Span {
  stage: string;
  from: number;
  to: number;
}

/** The stages of a history, one after the other, each until the next one begins. */
export function spans(history: Sample[]): Span[] {
  const result: Span[] = [];
  for (const { t, stage } of history) {
    const last = result[result.length - 1];
    if (last) last.to = t;
    if (last?.stage !== stage) result.push({ stage, from: t, to: t });
  }
  return result;
}

/** What the arm is doing, as a sentence. `holding`: the box on its suction cups. */
export function sentence(stage: string, item: string, holding: string): string {
  const box = item || holding || 'box';
  switch (stage) {
    case '':
      return holding ? `Carrying the ${holding}` : 'Waiting for a job';
    case 'looking':
      return `Looking for the ${box}`;
    case 'approaching':
      return `Driving up to the ${box}`;
    case 'gripping':
      return holding ? `Lifting the ${box}` : `Reaching for the ${box}`;
    case 'placing':
      return `Putting down the ${box}`;
    case 'folding':
      return holding ? `Folding in with the ${holding}` : 'Folding the arm';
    default:
      return stage.charAt(0).toUpperCase() + stage.slice(1);
  }
}

/** The arm's view and the signs the camera sees, for as long as somebody watches. */
export class ArmFeed {
  view: ArmView | null = null;
  readonly history: Sample[] = [];
  /** Increments with everything that arrives. */
  version = 0;
  private seen: TagDetections['detections'] = [];
  private seenAt = -Infinity;
  private readonly ends: (() => void)[];

  constructor(
    transport: Transport,
    private readonly now: () => number = () => performance.now(),
  ) {
    this.ends = [
      transport.subscribe('/arm/view', (view) => {
        this.view = view;
        const { sec, nanosec } = view.header.stamp;
        remember(this.history, { t: sec + nanosec * 1e-9, vacuum: view.vacuum, stage: view.stage });
        this.version++;
      }),
      transport.subscribe('/detections', ({ detections }) => {
        this.seen = detections;
        this.seenAt = this.now();
        this.version++;
      }),
    ];
  }

  get tags(): TagDetections['detections'] {
    return this.now() - this.seenAt < TAGS_STALE_MS ? this.seen : [];
  }

  close(): void {
    for (const end of this.ends) end();
  }
}
