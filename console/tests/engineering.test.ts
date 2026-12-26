import { describe, expect, it } from 'vitest';
import { costColour } from '../src/engineering/draw';
import {
  freshness,
  HISTORY_S,
  motions,
  project,
  remember,
  spans,
  type Sample,
} from '../src/engineering/feed';

const at = (t: number, state: number | null = 1): Sample => ({ t, state, wanted: 0.5, sent: 0.4 });

describe('the engineering view', () => {
  it('keeps the time the plot shows, and starts again with a new run', () => {
    const history = [at(0), at(10)];
    remember(history, at(HISTORY_S + 5));
    expect(history.map(({ t }) => t)).toEqual([10, HISTORY_S + 5]);
    remember(history, at(1));
    expect(history).toHaveLength(1);
  });

  it('divides the time into mission states without holes', () => {
    expect(spans([at(0, 0), at(1, 1), at(2, 1), at(3, 4)])).toEqual([
      { state: 0, from: 0, to: 1 },
      { state: 1, from: 1, to: 3 },
      { state: 4, from: 3, to: 3 },
    ]);
  });

  it('unpacks the motions the controller considers', () => {
    expect(motions([0, 0, 1, 0, 0, 0, 1, 1, 9], 2)).toEqual([
      [
        [0, 0],
        [1, 0],
      ],
      [
        [0, 0],
        [1, 1],
      ],
    ]);
    expect(motions([1, 2], 0)).toEqual([]);
  });

  it('finds a point ahead in the middle of the picture, and none behind', () => {
    const ahead = [400, -280, 0, 0, 250, 0, -280, 0, 1, 0, 0, 0];
    expect(project(ahead, 2, 0, 0)).toEqual({ u: 400, v: 250 });
    expect(project(ahead, -1, 0, 0)).toBeNull();
  });

  it('tells a fresh input from a late one and from none', () => {
    expect(freshness(10, 0.1)).toBe('good');
    expect(freshness(10, 0.9)).toBe('late');
    expect(freshness(1, 1.2)).toBe('good');
    expect(freshness(0, 3)).toBe('none');
    expect(freshness(0, -1)).toBe('none');
  });

  it('leaves free floor clear and marks what the robot would touch', () => {
    expect(costColour(0)[3]).toBe(0);
    expect(costColour(-1)[3]).toBe(0);
    expect(costColour(100)[3]).toBeGreaterThan(costColour(50)[3]);
  });
});
