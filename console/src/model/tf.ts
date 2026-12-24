import type { Quaternion, TFMessage } from '../ros/types';

export interface Pose2 {
  x: number;
  y: number;
  yaw: number;
}

export const IDENTITY: Pose2 = { x: 0, y: 0, yaw: 0 };

export const yawFromQuaternion = (q: Quaternion): number =>
  Math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));

export const quaternionFromYaw = (yaw: number): Quaternion => ({
  x: 0,
  y: 0,
  z: Math.sin(yaw / 2),
  w: Math.cos(yaw / 2),
});

export const normalizeAngle = (a: number): number => Math.atan2(Math.sin(a), Math.cos(a));

/** Pose of frame C in A, given B in A and C in B. */
export function compose(a: Pose2, b: Pose2): Pose2 {
  const c = Math.cos(a.yaw);
  const s = Math.sin(a.yaw);
  return {
    x: a.x + c * b.x - s * b.y,
    y: a.y + s * b.x + c * b.y,
    yaw: normalizeAngle(a.yaw + b.yaw),
  };
}

export function invert(p: Pose2): Pose2 {
  const c = Math.cos(p.yaw);
  const s = Math.sin(p.yaw);
  return { x: -c * p.x - s * p.y, y: s * p.x - c * p.y, yaw: normalizeAngle(-p.yaw) };
}

const clean = (frame: string): string => frame.replace(/^\//, '');

/** Planar TF tree holding the latest transform of each child frame. */
export class TfTree {
  private readonly edges = new Map<string, { parent: string; pose: Pose2 }>();

  update(message: TFMessage): void {
    for (const t of message.transforms) {
      const { translation, rotation } = t.transform;
      this.edges.set(clean(t.child_frame_id), {
        parent: clean(t.header.frame_id),
        pose: { x: translation.x, y: translation.y, yaw: yawFromQuaternion(rotation) },
      });
    }
  }

  clear(): void {
    this.edges.clear();
  }

  /** Pose of `source` expressed in `target`, or null when the frames are not connected. */
  lookup(target: string, source: string): Pose2 | null {
    const fromSource = this.chain(clean(source));
    const fromTarget = this.chain(clean(target));
    for (const [frame, targetInCommon] of fromTarget) {
      const sourceInCommon = fromSource.get(frame);
      if (sourceInCommon) return compose(invert(targetInCommon), sourceInCommon);
    }
    return null;
  }

  /** The pose of `frame` in itself and in each of its ancestors, nearest first. */
  private chain(frame: string): Map<string, Pose2> {
    const out = new Map<string, Pose2>([[frame, IDENTITY]]);
    let pose = IDENTITY;
    let edge = this.edges.get(frame);
    while (edge && !out.has(edge.parent)) {
      pose = compose(edge.pose, pose);
      out.set(edge.parent, pose);
      edge = this.edges.get(edge.parent);
    }
    return out;
  }
}
