import type { BoxSpots } from '../ros/types';

export interface Spot {
  along: number;
  inset: number;
}

/** The nearest place a box may be put. */
export function clampSpot(table: BoxSpots, { along, inset }: Spot): Spot {
  return {
    along: Math.min(table.along_max, Math.max(-table.along_max, along)),
    inset: Math.min(table.inset_max, Math.max(table.inset_min, inset)),
  };
}

/** A quarter turn looks like none, so angles stay between -45 and 45 degrees. */
export function wrapTurn(turn: number): number {
  const quarter = Math.PI / 2;
  return turn - quarter * Math.round(turn / quarter);
}

/** The middle of the widest gap between the boxes that stand on the table. */
export function freeSpot(table: BoxSpots): Spot {
  const edge = table.along_max + table.box_size;
  const taken = table.boxes.filter(({ on_table }) => on_table).map(({ along }) => along);
  const walls = [-edge, ...taken.sort((a, b) => a - b), edge];
  let best = { along: 0, gap: 0 };
  for (let i = 1; i < walls.length; i++) {
    const gap = walls[i]! - walls[i - 1]!;
    if (gap > best.gap) best = { along: (walls[i]! + walls[i - 1]!) / 2, gap };
  }
  return { along: best.along, inset: table.inset_min };
}
