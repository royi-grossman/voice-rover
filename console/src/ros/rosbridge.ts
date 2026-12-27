import type { ConnectionStatus, Transport } from './transport';
import { TOPICS, type TopicMap, type TopicName } from './types';

export interface SocketLike {
  readyState: number;
  send(data: string): void;
  close(): void;
  onopen: (() => void) | null;
  onclose: (() => void) | null;
  onmessage: ((event: { data: unknown }) => void) | null;
}

export type SocketFactory = (url: string) => SocketLike;

const OPEN = 1;
const MIN_DELAY_MS = 500;
const MAX_DELAY_MS = 5000;
const CONNECT_TIMEOUT_MS = 8000;
/** A running robot publishes /tf many times a second, so this long without a message is a fault. */
export const SILENT_AFTER_MS = 5000;

export const reconnectDelay = (attempts: number): number =>
  Math.min(MAX_DELAY_MS, MIN_DELAY_MS * 2 ** Math.max(0, attempts - 1));

/** Minimal rosbridge v2 client with automatic reconnect and resubscription. */
export class RosbridgeTransport implements Transport {
  private socket: SocketLike | null = null;
  private retry: ReturnType<typeof setTimeout> | undefined;
  private watchdog: ReturnType<typeof setTimeout> | undefined;
  private heartbeat: ReturnType<typeof setInterval> | undefined;
  private attempts = 0;
  /** When the last message of this connection arrived. */
  private lastMessage = 0;
  /** Silence is only a fault once the robot has published /tf on this connection. */
  private sawTf = false;
  private silent = false;
  private stopped = true;
  private readonly handlers = new Map<TopicName, ((msg: never) => void)[]>();
  private readonly advertised = new Set<TopicName>();
  private readonly statusListeners: ((status: ConnectionStatus) => void)[] = [];

  constructor(
    private readonly url: string,
    private readonly createSocket: SocketFactory = (u) => new WebSocket(u) as SocketLike,
  ) {}

  subscribe<T extends TopicName>(topic: T, handler: (msg: TopicMap[T]) => void): () => void {
    const list = this.handlers.get(topic);
    if (list) list.push(handler);
    else {
      this.handlers.set(topic, [handler]);
      this.sendSubscribe(topic);
    }
    return () => {
      const left = (this.handlers.get(topic) ?? []).filter((other) => other !== handler);
      if (left.length > 0) this.handlers.set(topic, left);
      else if (this.handlers.delete(topic) && this.socket?.readyState === OPEN) {
        this.send({ op: 'unsubscribe', topic });
      }
    };
  }

  publish<T extends TopicName>(topic: T, msg: TopicMap[T]): boolean {
    if (this.socket?.readyState !== OPEN) return false;
    if (!this.advertised.has(topic)) {
      this.advertised.add(topic);
      this.send({ op: 'advertise', topic, type: TOPICS[topic].type });
    }
    this.send({ op: 'publish', topic, msg });
    return true;
  }

  onStatus(listener: (status: ConnectionStatus) => void): void {
    this.statusListeners.push(listener);
  }

  connect(): void {
    this.stopped = false;
    this.open();
  }

  close(): void {
    this.stopped = true;
    clearTimeout(this.retry);
    clearTimeout(this.watchdog);
    clearInterval(this.heartbeat);
    const socket = this.socket;
    this.socket = null;
    socket?.close();
  }

  private open(): void {
    this.emit('connecting');
    let socket: SocketLike;
    try {
      socket = this.createSocket(this.url);
    } catch {
      // An invalid URL throws synchronously; treat it like a refused connection.
      this.scheduleRetry();
      return;
    }
    this.socket = socket;
    this.watchdog = setTimeout(() => {
      socket.close();
    }, CONNECT_TIMEOUT_MS);
    socket.onopen = () => {
      if (this.socket !== socket) return;
      clearTimeout(this.watchdog);
      this.attempts = 0;
      this.advertised.clear();
      this.emit('open');
      for (const topic of this.handlers.keys()) this.sendSubscribe(topic);
      this.watchForSilence();
    };
    socket.onclose = () => {
      if (this.socket !== socket) return;
      clearTimeout(this.watchdog);
      clearInterval(this.heartbeat);
      this.socket = null;
      this.scheduleRetry();
    };
    socket.onmessage = (event) => {
      if (this.socket !== socket) return;
      this.lastMessage = Date.now();
      if (this.silent) {
        this.silent = false;
        this.emit('open');
      }
      this.receive(event.data);
    };
  }

  /** When Wi-Fi or the robot's computer dies, the browser can keep the socket open for minutes. */
  private watchForSilence(): void {
    this.sawTf = false;
    this.silent = false;
    clearInterval(this.heartbeat);
    this.heartbeat = setInterval(() => {
      if (this.silent || !this.sawTf) return;
      if (Date.now() - this.lastMessage < SILENT_AFTER_MS) return;
      this.silent = true;
      this.emit('silent');
    }, 1000);
  }

  private scheduleRetry(): void {
    if (this.stopped) return;
    this.attempts += 1;
    this.emit('closed');
    clearTimeout(this.retry);
    this.retry = setTimeout(() => {
      this.open();
    }, reconnectDelay(this.attempts));
  }

  private receive(data: unknown): void {
    if (typeof data !== 'string') return;
    let packet: unknown;
    try {
      packet = JSON.parse(data);
    } catch {
      return;
    }
    if (typeof packet !== 'object' || packet === null) return;
    const { op, topic, msg } = packet as { op?: unknown; topic?: unknown; msg?: unknown };
    if (op !== 'publish' || typeof topic !== 'string' || typeof msg !== 'object' || !msg) return;
    if (topic === '/tf') this.sawTf = true;
    for (const handler of this.handlers.get(topic as TopicName) ?? []) {
      try {
        handler(msg as never);
      } catch (error) {
        console.error(`Bad message on ${topic}`, error);
      }
    }
  }

  private sendSubscribe(topic: TopicName): void {
    if (this.socket?.readyState !== OPEN) return;
    const { type, throttleMs, queueLength } = TOPICS[topic];
    this.send({
      op: 'subscribe',
      topic,
      type,
      ...(throttleMs === undefined ? {} : { throttle_rate: throttleMs }),
      ...(queueLength === undefined ? {} : { queue_length: queueLength }),
    });
  }

  private send(packet: object): void {
    this.socket?.send(JSON.stringify(packet));
  }

  private emit(state: ConnectionStatus['state']): void {
    for (const listener of this.statusListeners) listener({ state, attempts: this.attempts });
  }
}
