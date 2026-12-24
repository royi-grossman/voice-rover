import { describe, expect, it } from 'vitest';
import {
  compose,
  invert,
  quaternionFromYaw,
  TfTree,
  yawFromQuaternion,
  type Pose2,
} from '../src/model/tf';

const transform = (parent: string, child: string, x: number, y: number, yaw: number) => ({
  header: { stamp: { sec: 0, nanosec: 0 }, frame_id: parent },
  child_frame_id: child,
  transform: { translation: { x, y, z: 0 }, rotation: quaternionFromYaw(yaw) },
});

const close = (actual: Pose2 | null, x: number, y: number, yaw: number) => {
  expect(actual).not.toBeNull();
  expect(actual!.x).toBeCloseTo(x);
  expect(actual!.y).toBeCloseTo(y);
  expect(actual!.yaw).toBeCloseTo(yaw);
};

describe('TF composition', () => {
  it('converts between yaw and quaternion', () => {
    for (const yaw of [-3, -1.2, 0, 0.7, 3.1]) {
      expect(yawFromQuaternion(quaternionFromYaw(yaw))).toBeCloseTo(yaw);
    }
  });

  it('composes and inverts', () => {
    const a = { x: 1, y: 2, yaw: Math.PI / 2 };
    close(compose(a, { x: 1, y: 0, yaw: 0 }), 1, 3, Math.PI / 2);
    close(compose(a, invert(a)), 0, 0, 0);
  });

  it('chains map -> odom -> base_footprint -> lidar', () => {
    const tree = new TfTree();
    expect(tree.lookup('map', 'base_footprint')).toBeNull();
    tree.update({ transforms: [transform('odom', 'base_footprint', 2, 0, 0)] });
    expect(tree.lookup('map', 'base_footprint')).toBeNull();
    tree.update({ transforms: [transform('map', 'odom', 1, 1, Math.PI / 2)] });
    close(tree.lookup('map', 'base_footprint'), 1, 3, Math.PI / 2);
    tree.update({ transforms: [transform('base_footprint', '/lidar_link', 0.5, 0, 0)] });
    close(tree.lookup('map', 'lidar_link'), 1, 3.5, Math.PI / 2);
    close(tree.lookup('lidar_link', 'base_footprint'), -0.5, 0, 0);
  });

  it('uses the newest transform and survives a cycle', () => {
    const tree = new TfTree();
    tree.update({ transforms: [transform('map', 'odom', 1, 0, 0)] });
    tree.update({ transforms: [transform('map', 'odom', 4, 0, 0)] });
    close(tree.lookup('map', 'odom'), 4, 0, 0);
    tree.update({ transforms: [transform('odom', 'map', 0, 0, 0)] });
    expect(() => tree.lookup('map', 'nowhere')).not.toThrow();
  });
});
