/** What rover_lookout publishes on /lookout/report: the latest things found on the floor. */

import type { FallenThingArray } from '../ros/types';

export interface Thing {
  id: number;
  time: string;
  /** In the map, m. */
  x: number;
  y: number;
  /** The nearest known place and how far it is, or ''. */
  place: string;
  distance: number;
  /** Base64 JPEG, or ''. */
  photo: string;
}

export function toThings(msg: FallenThingArray): Thing[] {
  return msg.things.map((t) => {
    const { sec } = t.header.stamp;
    return {
      id: t.id,
      // The stamp is the simulator's time: seconds since its start.
      time: `${Math.floor(sec / 60)} min ${sec % 60} s`,
      x: t.pose.position.x,
      y: t.pose.position.y,
      place: t.place,
      distance: t.distance,
      photo: t.photo.data,
    };
  });
}

export function where({ x, y, place, distance }: Thing): string {
  const at = `x ${x.toFixed(1)} m, y ${y.toFixed(1)} m`;
  return place ? `${distance.toFixed(1)} m from ${place} (${at})` : at;
}
