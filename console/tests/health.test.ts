import { describe, expect, it } from 'vitest';
import { isOld, parseHealth, STALE, STALE_MS } from '../src/diagnostics/health';

const status = (name: string, level: number, message = '') => ({ name, level, message });

describe('diagnostics', () => {
  it('sorts the checks by part of the robot', () => {
    const health = parseHealth(
      [
        status('/Rover/Computer', STALE, 'Stale'),
        status('/Rover/Sensors', 1, 'Warning'),
        status('/Rover/Sensors/IMU', 0, '100 Hz'),
        status('/Rover/Sensors/Lidar', 1, 'slow: 5 of 10 Hz'),
        status('/Rover', 2, 'Error'),
      ],
      0,
    );
    expect(health.level).toBe(2);
    expect(health.parts).toEqual([
      { name: 'Computer', level: STALE, checks: [] },
      {
        name: 'Sensors',
        level: 1,
        checks: [
          { name: 'IMU', level: 0, message: '100 Hz' },
          { name: 'Lidar', level: 1, message: 'slow: 5 of 10 Hz' },
        ],
      },
    ]);
  });

  it('knows when a report is too old to say anything', () => {
    const health = parseHealth([status('/Rover', 0)], 0);
    expect(isOld(health, STALE_MS)).toBe(false);
    expect(isOld(health, STALE_MS + 1)).toBe(true);
  });
});
