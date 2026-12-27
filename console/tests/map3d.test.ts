import { describe, expect, it } from 'vitest';
import { decodeCloud, heightColour, project } from '../src/map3d/cloud';

const message = (points: number[][]) => {
  const view = new DataView(new ArrayBuffer(points.length * 16));
  points.forEach((p, i) => p.forEach((v, a) => view.setFloat32(i * 16 + a * 4, v, true)));
  return {
    header: { stamp: { sec: 0, nanosec: 0 }, frame_id: 'map' },
    height: 1,
    width: points.length,
    fields: ['x', 'y', 'z'].map((name, i) => ({ name, offset: i * 4 })),
    point_step: 16,
    data: btoa(String.fromCharCode(...new Uint8Array(view.buffer))),
  };
};

describe('3D map', () => {
  it('reads the points of a cloud and refuses a short one', () => {
    expect([...decodeCloud(message([[1, 2, 0.5]]))]).toEqual([1, 2, 0.5]);
    expect(decodeCloud({ ...message([[1, 2, 3]]), width: 2 })).toHaveLength(0);
    expect(decodeCloud({ ...message([]), data: '*' })).toHaveLength(0);
  });

  it('looks straight down and turns about the vertical', () => {
    const top = project(1, 2, 3, 0, Math.PI / 2);
    expect([top.x, Math.round(top.y)]).toEqual([1, -2]);
    expect(project(1, 0, 0, Math.PI / 2, 0.5).x).toBeCloseTo(0);
  });

  it('colours by height', () => {
    expect(heightColour(0)).toContain('220');
    expect(heightColour(5)).toContain('hsl(0 ');
  });
});
