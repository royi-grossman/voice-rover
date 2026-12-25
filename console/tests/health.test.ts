import { describe, expect, it } from 'vitest';
import { aged, mergeHealth, STALE, STALE_MS } from '../src/diagnostics/health';

describe('diagnostics', () => {
  it('updates only what a message names and ages the rest', () => {
    let checks = mergeHealth([], [{ level: 0, name: 'diagnostics: Lidar', message: '10 Hz' }], 0);
    checks = mergeHealth(checks, [{ level: 1, name: 'Nav2 Health', message: 'x' }], STALE_MS);
    expect(checks.map((c) => c.name)).toEqual(['Lidar', 'Nav2 Health']);
    expect(aged(checks, STALE_MS + 1).map((c) => c.level)).toEqual([STALE, 1]);
  });
});
