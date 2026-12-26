import { gridFromMessage, type Grid } from '../model/grid';
import type { Transport } from '../ros/transport';
import type { EngineeringView, TagDetections } from '../ros/types';

/** Seconds of simulated time the plots cover. */
export const HISTORY_S = 40;
const TAGS_STALE_MS = 700;

export interface Sample {
  /** Simulated time, s. */
  t: number;
  state: number | null;
  wanted: number;
  sent: number;
}

/** Appends in place, forgets what is too old. Time running backwards means a new run. */
export function remember(history: Sample[], sample: Sample): void {
  const last = history[history.length - 1];
  if (last && sample.t < last.t) history.length = 0;
  else if (last?.t === sample.t) return;
  history.push(sample);
  const first = history.findIndex(({ t }) => t >= sample.t - HISTORY_S);
  if (first > 0) history.splice(0, first);
}

export interface Span {
  state: number | null;
  from: number;
  to: number;
}

/** The mission's states, one after the other, each until the next begins. */
export function spans(history: Sample[]): Span[] {
  const result: Span[] = [];
  for (const { t, state } of history) {
    const last = result[result.length - 1];
    if (last) last.to = t;
    if (last?.state !== state) result.push({ state, from: t, to: t });
  }
  return result;
}

/** Flat x, y numbers as motions of `points` points each. */
export function motions(flat: number[], points: number): [number, number][][] {
  const result: [number, number][][] = [];
  if (points < 2) return result;
  for (let i = 0; i + points * 2 <= flat.length; i += points * 2) {
    const one: [number, number][] = [];
    for (let k = i; k < i + points * 2; k += 2) one.push([flat[k]!, flat[k + 1]!]);
    result.push(one);
  }
  return result;
}

export interface Pixel {
  u: number;
  v: number;
}

/** Where a point of the robot's frame is in the camera's image; null when behind the camera. */
export function project(m: number[], x: number, y: number, z: number): Pixel | null {
  const row = (i: number) => m[i]! * x + m[i + 1]! * y + m[i + 2]! * z + m[i + 3]!;
  const w = row(8);
  return w > 0.1 ? { u: row(0) / w, v: row(4) / w } : null;
}

export type Freshness = 'good' | 'late' | 'none';

/**
 * Whether an input still comes. The path is only planned while the robot has a goal, and signs and
 * people only count when the camera runs, so what matters is the age against the usual spacing.
 */
export function freshness(rate: number, age: number): Freshness {
  if (age < 0 || rate <= 0) return 'none';
  return age <= Math.max(0.4, 2.5 / rate) ? 'good' : 'late';
}

/** Everything the engineering view needs beyond the map, for as long as somebody watches. */
export class EngineeringFeed {
  view: EngineeringView | null = null;
  costmap: { grid: Grid; frame: string } | null = null;
  readonly history: Sample[] = [];
  /** Increments with everything that arrives. */
  version = 0;
  costmapVersion = 0;
  private seen: TagDetections['detections'] = [];
  private seenAt = -Infinity;
  private readonly ends: (() => void)[];

  constructor(
    transport: Transport,
    state: () => number | null,
    private readonly now: () => number = () => performance.now(),
  ) {
    this.ends = [
      transport.subscribe('/engineering/view', (view) => {
        this.view = view;
        const { sec, nanosec } = view.header.stamp;
        remember(this.history, {
          t: sec + nanosec * 1e-9,
          state: state(),
          wanted: view.wanted_speed,
          sent: view.sent_speed,
        });
        this.version++;
      }),
      transport.subscribe('/local_costmap/costmap', (message) => {
        const grid = gridFromMessage(message);
        if (!grid) return;
        this.costmap = { grid, frame: message.header.frame_id };
        this.costmapVersion++;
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
