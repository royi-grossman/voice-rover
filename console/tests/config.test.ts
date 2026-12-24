import { describe, expect, it } from 'vitest';
import { readConfig } from '../src/config';

describe('configuration', () => {
  it('defaults to rosbridge on this host', () => {
    expect(readConfig('', 'localhost', null)).toEqual({
      url: 'ws://localhost:9090',
      mock: false,
      capture: false,
    });
  });

  it('prefers ?ws=, then the saved address, then the build default', () => {
    const saved = 'ws://saved:1';
    expect(readConfig('?ws=ws://query:2', 'h', saved, 'ws://build:3').url).toBe('ws://query:2');
    expect(readConfig('?ws=http://no', 'h', saved, 'ws://build:3').url).toBe(saved);
    expect(readConfig('', 'h', null, 'ws://build:3').url).toBe('ws://build:3');
  });

  it('reads the mode flags', () => {
    expect(readConfig('?mock=1&capture=1', 'h', null)).toMatchObject({
      mock: true,
      capture: true,
    });
    expect(readConfig('?mock=0', 'h', null).mock).toBe(false);
  });
});
