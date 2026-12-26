import { describe, expect, it } from 'vitest';
import { wish } from '../src/drive/drive';

describe('manual driving', () => {
  it('turns held keys and buttons into a wish', () => {
    expect(wish(new Set())).toEqual({ linear: 0, angular: 0 });
    expect(wish(new Set(['w', 'a']))).toEqual({ linear: 0.4, angular: 1 });
    expect(wish(new Set(['back', 'right']))).toEqual({ linear: -0.15, angular: -1 });
    expect(wish(new Set(['left', 'd']))).toEqual({ linear: 0, angular: 0 });
  });
});
