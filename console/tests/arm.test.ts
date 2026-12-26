import { describe, expect, it } from 'vitest';
import { HISTORY_S, project, remember, sentence, spans, type Sample } from '../src/model/arm';

/** A camera at the origin of the robot's frame that looks ahead: 280 px focal length, 800x500. */
const AHEAD = [400, -280, 0, 0, 250, 0, -280, 0, 1, 0, 0, 0];

const samples = (...list: [number, string][]): Sample[] =>
  list.map(([t, stage]) => ({ t, stage, gap: 0.1 }));

describe('drawing into the camera picture', () => {
  it('finds the pixel of a point', () => {
    expect(project(AHEAD, { x: 2, y: 0, z: 0 })).toEqual({ u: 400, v: 250 });
    expect(project(AHEAD, { x: 1, y: 0.5, z: -0.25 })).toEqual({ u: 260, v: 320 });
  });

  it('has none for a point behind the camera', () => {
    expect(project(AHEAD, { x: -1, y: 0, z: 0 })).toBeNull();
  });
});

describe('the history of the fingers', () => {
  it('forgets what is older than the plot', () => {
    const history = samples([0, 'looking'], [10, 'looking']);
    remember(history, { t: HISTORY_S + 5, gap: 0.1, stage: 'gripping' });
    expect(history.map(({ t }) => t)).toEqual([10, HISTORY_S + 5]);
  });

  it('starts again when the simulation does', () => {
    const history = samples([100, 'looking'], [101, 'looking']);
    remember(history, { t: 0.1, gap: 0.1, stage: '' });
    expect(history).toHaveLength(1);
  });

  it('is divided into stages without holes', () => {
    const history = samples(
      [0, ''],
      [1, 'looking'],
      [2, 'looking'],
      [3, 'gripping'],
      [4, 'gripping'],
    );
    expect(spans(history)).toEqual([
      { stage: '', from: 0, to: 1 },
      { stage: 'looking', from: 1, to: 3 },
      { stage: 'gripping', from: 3, to: 4 },
    ]);
  });
});

describe('what the arm is doing, in words', () => {
  it.each([
    ['', '', '', 'Waiting for a job'],
    ['', '', 'red box', 'Carrying the red box'],
    ['looking', 'red box', '', 'Looking for the red box'],
    ['gripping', 'red box', '', 'Reaching for the red box'],
    ['gripping', 'red box', 'red box', 'Lifting the red box'],
    ['folding', '', '', 'Folding the arm'],
    ['looking again', 'red box', '', 'Looking again'],
  ])('%s, %s, %s: %s', (stage, item, holding, words) => {
    expect(sentence(stage, item, holding)).toBe(words);
  });
});
