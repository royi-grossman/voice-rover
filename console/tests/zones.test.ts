import { describe, expect, it } from 'vitest';
import { addRequest, toZones } from '../src/zones/zones';
import { ZoneKindCode, ZoneOp } from '../src/ros/types';

const header = { stamp: { sec: 0, nanosec: 0 }, frame_id: 'map' };
const min = { x: 1, y: 2, z: 0 };
const max = { x: 3, y: 4, z: 0 };

describe('zones', () => {
  it('reads the list and leaves out kinds it does not know', () => {
    const zones = toZones({
      header,
      zones: [
        { kind: ZoneKindCode.SLOW, min, max },
        { kind: 9, min, max },
      ],
    });
    expect(zones).toEqual([{ kind: 'slow', from: min, to: max }]);
  });

  it('asks for a zone between the two corners drawn', () => {
    const request = addRequest({ kind: 'keepout', from: { x: 1, y: 2 }, to: { x: 3, y: 4 } });
    expect(request).toEqual({ op: ZoneOp.ADD, zone: { kind: ZoneKindCode.KEEPOUT, min, max } });
  });
});
