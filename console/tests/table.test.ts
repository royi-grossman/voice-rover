import { describe, expect, it } from 'vitest';
import { clampSpot, freeSpot, wrapTurn } from '../src/model/table';
import type { BoxSpots } from '../src/ros/types';

const table = (...boxes: [string, number | null][]): BoxSpots => ({
  boxes: boxes.map(([item, along]) => ({
    item,
    on_table: along !== null,
    along: along ?? 0,
    inset: 0.07,
    turn: 0,
  })),
  width: 0.7,
  depth: 0.4,
  box_size: 0.09,
  along_max: 0.29,
  inset_min: 0.065,
  inset_max: 0.11,
  refused: '',
});

describe('the pick-up table', () => {
  it('keeps boxes within reach of the arm', () => {
    expect(clampSpot(table(), { along: 0.5, inset: 0.3 })).toEqual({ along: 0.29, inset: 0.11 });
    expect(clampSpot(table(), { along: -0.1, inset: 0.08 })).toEqual({ along: -0.1, inset: 0.08 });
  });

  it('takes a quarter turn for none', () => {
    expect(wrapTurn(Math.PI / 2)).toBeCloseTo(0);
    expect(wrapTurn(1)).toBeCloseTo(1 - Math.PI / 2);
    expect(wrapTurn(-0.3)).toBeCloseTo(-0.3);
  });

  it('brings a box back to the widest gap', () => {
    const { along } = freeSpot(table(['red box', null], ['blue box', 0], ['green box', -0.2]));
    expect(along).toBeCloseTo(0.19);
    expect(freeSpot(table(['red box', null])).along).toBeCloseTo(0);
  });
});
