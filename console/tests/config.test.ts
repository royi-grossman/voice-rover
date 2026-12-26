import { describe, expect, it } from 'vitest';
import { readConfig } from '../src/config';

describe('configuration', () => {
  it('defaults to rosbridge on this host', () => {
    expect(readConfig('', 'localhost', null)).toEqual({
      url: 'ws://localhost:9090',
      mock: false,
      capture: false,
      engineering: false,
      arm: false,
    });
  });

  it('prefers ?ws=, then the saved address, then the build default', () => {
    const saved = 'ws://saved:1';
    expect(readConfig('?ws=ws://h:2', 'h', saved, 'ws://build:3').url).toBe('ws://h:2');
    expect(readConfig('?ws=http://no', 'h', saved, 'ws://build:3').url).toBe(saved);
    expect(readConfig('', 'h', null, 'ws://build:3').url).toBe('ws://build:3');
  });

  it('takes ?ws= for the page host only', () => {
    for (const other of ['ws://evil:9090', 'ws://h.evil', 'ws://h@evil', 'ws://[']) {
      expect(readConfig(`?ws=${other}`, 'h', null).url).toBe('ws://h:9090');
    }
  });

  it('reads the mode flags', () => {
    expect(readConfig('?mock=1&capture=1', 'h', null)).toMatchObject({
      mock: true,
      capture: true,
    });
    expect(readConfig('?mock=0', 'h', null).mock).toBe(false);
  });
});
