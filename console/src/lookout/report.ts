/** What rover_lookout publishes on /lookout/report: the latest things found on the floor. */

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

export function parseThings(data: string): Thing[] {
  try {
    const { things } = JSON.parse(data) as { things?: Partial<Thing>[] };
    return (things ?? []).flatMap((t) =>
      typeof t.x === 'number' && typeof t.y === 'number'
        ? [
            {
              id: t.id ?? 0,
              time: t.time ?? '',
              x: t.x,
              y: t.y,
              place: t.place ?? '',
              distance: t.distance ?? 0,
              photo: t.photo ?? '',
            },
          ]
        : [],
    );
  } catch {
    return [];
  }
}

export function where({ x, y, place, distance }: Thing): string {
  const at = `x ${x.toFixed(1)} m, y ${y.toFixed(1)} m`;
  return place ? `${distance.toFixed(1)} m from ${place} (${at})` : at;
}
