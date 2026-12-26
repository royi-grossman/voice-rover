import { describe, expect, it } from 'vitest';
import { summary, timeOf } from '../src/nightwatch/report';

const visit = {
  place: 'area A',
  visit: 2,
  taken: { sec: 3600, nanosec: 0 },
  compared: true,
  appeared: [{ x: 1, y: 2, z: 0 }],
  gone: [],
  photo: { format: 'jpeg', data: 'eA==' },
};

describe('patrol photos', () => {
  it('says what changed', () => {
    expect(summary(visit)).toBe('1 new');
    expect(summary({ ...visit, appeared: [] })).toBe('no change found');
    expect(summary({ ...visit, compared: false })).toBe('seen from too differently to compare');
    expect(summary({ ...visit, visit: 1, compared: false })).toBe('first visit');
  });

  it('gives the time of day', () => {
    expect(timeOf(visit)).toMatch(/^\d\d:\d\d$/);
  });
});
