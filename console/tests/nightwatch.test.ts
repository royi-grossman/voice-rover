import { describe, expect, it } from 'vitest';
import { parseReport, summary } from '../src/nightwatch/report';

describe('patrol photos', () => {
  it('reads a report and says what changed', () => {
    const [visit] = parseReport(
      JSON.stringify({
        places: [
          {
            place: 'area A',
            visit: 2,
            compared: true,
            appeared: [[1, 2]],
            gone: [],
            photo: 'eA==',
          },
          { place: 'no photo' },
        ],
      }),
    );
    expect(visit && summary(visit)).toBe('1 new');
  });

  it('ignores what is not a report', () => {
    expect(parseReport('not json')).toEqual([]);
    expect(parseReport('{}')).toEqual([]);
  });
});
