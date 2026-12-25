import type { PointCloud2 } from '../ros/types';

/** The x, y, z of every point, one after the other. Empty if the message makes no sense. */
export function decodeCloud(msg: PointCloud2): Float32Array {
  const offsets = ['x', 'y', 'z'].map((n) => msg.fields.find((f) => f.name === n)?.offset);
  const count = msg.width * msg.height;
  let bytes: string;
  try {
    bytes = atob(msg.data);
  } catch {
    return new Float32Array();
  }
  if (offsets.includes(undefined) || bytes.length < count * msg.point_step) {
    return new Float32Array();
  }
  const view = new DataView(Uint8Array.from(bytes, (c) => c.charCodeAt(0)).buffer);
  const out = new Float32Array(count * 3);
  for (let i = 0; i < count; i++) {
    offsets.forEach((offset, axis) => {
      out[i * 3 + axis] = view.getFloat32(i * msg.point_step + offset!, true);
    });
  }
  return out;
}

export interface Projected {
  x: number;
  y: number;
  z: number;
  /** Larger is farther from the viewer. */
  depth: number;
}

/** A parallel view turned by `azimuth` about the vertical and looking down by `elevation`. */
export function project(
  x: number,
  y: number,
  z: number,
  azimuth: number,
  elevation: number,
): Projected {
  const across = x * Math.cos(azimuth) - y * Math.sin(azimuth);
  const away = x * Math.sin(azimuth) + y * Math.cos(azimuth);
  return {
    x: across,
    y: -(away * Math.sin(elevation) + z * Math.cos(elevation)),
    z,
    depth: away * Math.cos(elevation) - z * Math.sin(elevation),
  };
}

/** Blue at the floor, through green, to red at `top` metres. */
export const heightColour = (z: number, top = 2): string =>
  `hsl(${Math.round(220 - 220 * Math.min(1, Math.max(0, z / top)))} 80% 58%)`;
