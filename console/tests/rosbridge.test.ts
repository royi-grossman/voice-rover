import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import {
  reconnectDelay,
  RosbridgeTransport,
  SILENT_AFTER_MS,
  type SocketLike,
} from '../src/ros/rosbridge';
import type { ConnectionStatus } from '../src/ros/transport';

class FakeSocket implements SocketLike {
  readyState = 0;
  sent: Record<string, unknown>[] = [];
  onopen: (() => void) | null = null;
  onclose: (() => void) | null = null;
  onmessage: ((event: { data: unknown }) => void) | null = null;
  send(data: string) {
    this.sent.push(JSON.parse(data) as Record<string, unknown>);
  }
  close() {
    this.readyState = 3;
    this.onclose?.();
  }
  open() {
    this.readyState = 1;
    this.onopen?.();
  }
  receive(packet: unknown) {
    this.onmessage?.({ data: typeof packet === 'string' ? packet : JSON.stringify(packet) });
  }
}

function setup() {
  const sockets: FakeSocket[] = [];
  const statuses: ConnectionStatus[] = [];
  const transport = new RosbridgeTransport('ws://test', () => {
    const socket = new FakeSocket();
    sockets.push(socket);
    return socket;
  });
  transport.onStatus((status) => statuses.push(status));
  return { sockets, statuses, transport };
}

describe('rosbridge transport', () => {
  beforeEach(() => {
    vi.useFakeTimers();
  });
  afterEach(() => {
    vi.useRealTimers();
  });

  it('subscribes with type and throttling once open', () => {
    const { sockets, transport } = setup();
    transport.subscribe('/map', () => undefined);
    transport.subscribe('/tf', () => undefined);
    transport.connect();
    sockets[0]!.open();
    expect(sockets[0]!.sent).toEqual([
      {
        op: 'subscribe',
        topic: '/map',
        type: 'nav_msgs/msg/OccupancyGrid',
        throttle_rate: 500,
        queue_length: 1,
      },
      { op: 'subscribe', topic: '/tf', type: 'tf2_msgs/msg/TFMessage' },
    ]);
  });

  it('unsubscribes when the last reader leaves', () => {
    const { sockets, transport } = setup();
    transport.connect();
    sockets[0]!.open();
    const ends = [1, 2].map(() => transport.subscribe('/engineering/view', () => undefined));
    ends[0]!();
    expect(sockets[0]!.sent.map((p) => p.op)).toEqual(['subscribe']);
    ends[1]!();
    expect(sockets[0]!.sent.map((p) => p.op)).toEqual(['subscribe', 'unsubscribe']);
  });

  it('delivers publications and ignores junk', () => {
    const { sockets, transport } = setup();
    const got: string[] = [];
    transport.subscribe('/voice/say', (m) => got.push(m.data));
    transport.connect();
    sockets[0]!.open();
    sockets[0]!.receive('not json');
    sockets[0]!.receive({ op: 'status', msg: 'x' });
    sockets[0]!.receive({ op: 'publish', topic: '/voice/say', msg: { data: 'hello' } });
    expect(got).toEqual(['hello']);
  });

  it('keeps running when a handler throws on a malformed message', () => {
    const { sockets, transport } = setup();
    const error = vi.spyOn(console, 'error').mockImplementation(() => undefined);
    transport.subscribe('/tf', (m) => m.transforms.forEach(() => undefined));
    transport.connect();
    sockets[0]!.open();
    expect(() => sockets[0]!.receive({ op: 'publish', topic: '/tf', msg: {} })).not.toThrow();
    expect(error).toHaveBeenCalled();
    error.mockRestore();
  });

  it('advertises once, and refuses to publish while disconnected', () => {
    const { sockets, transport } = setup();
    transport.connect();
    expect(transport.publish('/voice/text_in', { data: 'stop' })).toBe(false);
    sockets[0]!.open();
    expect(transport.publish('/voice/text_in', { data: 'stop' })).toBe(true);
    transport.publish('/voice/text_in', { data: 'stop' });
    expect(sockets[0]!.sent.map((p) => p.op)).toEqual(['advertise', 'publish', 'publish']);
  });

  it('reconnects with backoff, resubscribes and re-advertises', () => {
    const { sockets, statuses, transport } = setup();
    transport.subscribe('/scan', () => undefined);
    transport.connect();
    sockets[0]!.open();
    transport.publish('/voice/text_in', { data: 'a' });
    sockets[0]!.close();
    expect(statuses.at(-1)).toEqual({ state: 'closed', attempts: 1 });
    vi.advanceTimersByTime(reconnectDelay(1));
    sockets[1]!.close();
    vi.advanceTimersByTime(reconnectDelay(2));
    sockets[2]!.open();
    transport.publish('/voice/text_in', { data: 'b' });
    expect(sockets[2]!.sent.map((p) => p.op)).toEqual(['subscribe', 'advertise', 'publish']);
    expect(statuses.at(-1)).toEqual({ state: 'open', attempts: 0 });
  });

  it('reports a connection that has gone silent, and its recovery', () => {
    const { sockets, statuses, transport } = setup();
    const message = { op: 'publish', topic: '/tf', msg: { transforms: [] } };
    transport.connect();
    sockets[0]!.open();
    // A bridge without a running robot has nothing to say yet, or only latched messages.
    vi.advanceTimersByTime(3 * SILENT_AFTER_MS);
    expect(statuses.at(-1)?.state).toBe('open');
    sockets[0]!.receive({ op: 'publish', topic: '/places', msg: { places: [] } });
    vi.advanceTimersByTime(3 * SILENT_AFTER_MS);
    expect(statuses.at(-1)?.state).toBe('open');

    sockets[0]!.receive(message);
    vi.advanceTimersByTime(SILENT_AFTER_MS - 1000);
    expect(statuses.at(-1)?.state).toBe('open');
    vi.advanceTimersByTime(2000);
    expect(statuses.at(-1)?.state).toBe('silent');
    sockets[0]!.receive(message);
    expect(statuses.at(-1)?.state).toBe('open');
    expect(sockets).toHaveLength(1);

    sockets[0]!.close();
    vi.advanceTimersByTime(100);
    expect(statuses.at(-1)?.state).toBe('closed');
  });

  it('gives up on a hanging connection and stops for good when closed', () => {
    const { sockets, transport } = setup();
    transport.connect();
    vi.advanceTimersByTime(8000 + reconnectDelay(1));
    expect(sockets).toHaveLength(2);
    transport.close();
    vi.advanceTimersByTime(60_000);
    expect(sockets).toHaveLength(2);
    expect(reconnectDelay(30)).toBe(5000);
  });
});
