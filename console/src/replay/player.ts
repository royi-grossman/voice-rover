import type { ConnectionStatus, Transport } from '../ros/transport';
import type { TopicMap, TopicName } from '../ros/types';
import type { Tape, Recorded } from './recording';

/** Of these only the newest says anything, so a jump delivers one instead of thousands. */
const LATEST_ONLY = new Set(['/map', '/scan', '/camera/image_raw/compressed', '/people/tracks']);

/** A camera image as rosbridge would send it: the bytes as base64. */
function asRosbridge(topic: string, message: unknown): unknown {
  if (topic !== '/camera/image_raw/compressed') return message;
  const image = message as { data: Uint8Array };
  let text = '';
  for (let i = 0; i < image.data.length; i += 0x8000) {
    text += String.fromCharCode(...image.data.subarray(i, i + 0x8000));
  }
  return { ...image, data: btoa(text) };
}

/** Stands in for the robot: the console's session cannot tell the difference. */
export class TapeTransport implements Transport {
  private readonly handlers = new Map<string, (message: unknown) => void>();
  private next = 0;
  /** Where the tape stands, in milliseconds from its start. */
  position = 0;
  /** The time of the message being delivered, for the conversation log. */
  private delivering = 0;

  constructor(readonly tape: Tape) {}

  /** Seconds since 1970 -> milliseconds, what Session takes as its clock. */
  readonly now = (): number => this.tape.start * 1000 + this.delivering;

  subscribe<T extends TopicName>(topic: T, handler: (msg: TopicMap[T]) => void): () => void {
    const kept = handler as (message: unknown) => void;
    this.handlers.set(topic, kept);
    return () => {
      if (this.handlers.get(topic) === kept) this.handlers.delete(topic);
    };
  }

  /** Nothing can be sent to a recording. */
  publish(): boolean {
    return false;
  }

  onStatus(listener: (status: ConnectionStatus) => void): void {
    this.status = listener;
  }

  private status: (status: ConnectionStatus) => void = () => undefined;

  connect(): void {
    this.status({ state: 'open', attempts: 0 });
  }

  close(): void {}

  /**
   * Delivers what was recorded up to `position`. Going back starts over, and then the caller has to
   * make the receiver forget what it knows.
   */
  seek(position: number): void {
    const target = Math.min(Math.max(position, 0), this.tape.duration);
    if (target < this.position) this.next = 0;
    this.position = target;
    const { messages } = this.tape;
    const latest = new Map<string, Recorded>();
    while (this.next < messages.length && messages[this.next]!.at <= target) {
      const message = messages[this.next++]!;
      if (LATEST_ONLY.has(message.topic)) latest.set(message.topic, message);
      else this.deliver(message);
    }
    // Last, so that the scan is drawn from where the robot is by then.
    for (const message of latest.values()) this.deliver(message);
  }

  /** Once more the newest of a topic: the camera and the people fade when nothing arrives. */
  refresh(topic: TopicName): void {
    for (let i = this.next - 1; i >= 0; i--) {
      const message = this.tape.messages[i]!;
      if (message.topic === topic) {
        this.deliver(message);
        return;
      }
    }
  }

  private deliver({ topic, at, read }: Recorded): void {
    const handler = this.handlers.get(topic);
    if (!handler) return;
    this.delivering = at;
    handler(asRosbridge(topic, read()));
  }
}
