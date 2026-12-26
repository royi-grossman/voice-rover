import { parse } from '@foxglove/rosmsg';
import { MessageReader } from '@foxglove/rosmsg2-serialization';
import { McapStreamReader, type McapTypes } from '@mcap/core';

export interface Recorded {
  topic: string;
  /** Milliseconds since the first message. */
  at: number;
  /** Decodes on demand: most camera images of a recording are never shown. */
  read: () => unknown;
}

export interface Tape {
  /** Sorted by time. */
  messages: Recorded[];
  /** Seconds since 1970 of the first message. */
  start: number;
  duration: number;
}

/** A rosbag2 MCAP file, also one that was cut off. Throws when nothing in it can be read. */
export function readTape(file: Uint8Array): Tape {
  const reader = new McapStreamReader();
  reader.append(file);
  const schemas = new Map<number, McapTypes.TypedMcapRecords['Schema']>();
  const channels = new Map<number, { topic: string; decoder: MessageReader }>();
  const found: { topic: string; time: bigint; decoder: MessageReader; data: Uint8Array }[] = [];

  try {
    for (let record = reader.nextRecord(); record; record = reader.nextRecord()) {
      if (record.type === 'Schema') schemas.set(record.id, record);
      else if (record.type === 'Channel') {
        const schema = schemas.get(record.schemaId);
        if (schema?.encoding !== 'ros2msg' || record.messageEncoding !== 'cdr') continue;
        const definitions = parse(new TextDecoder().decode(schema.data), { ros2: true });
        channels.set(record.id, {
          topic: record.topic,
          decoder: new MessageReader(definitions),
        });
      } else if (record.type === 'Message') {
        const channel = channels.get(record.channelId);
        if (channel) {
          found.push({ ...channel, time: record.logTime, data: record.data.slice() });
        }
      }
    }
  } catch (error) {
    // A damaged end: keep what was read before it.
    if (!found.length) throw error;
  }
  if (!found.length) throw new Error('No ROS 2 messages in this file.');

  found.sort((a, b) => (a.time < b.time ? -1 : a.time > b.time ? 1 : 0));
  const first = found[0]!.time;
  const messages = found.map(({ topic, time, decoder, data }) => ({
    topic,
    at: Number((time - first) / 1000000n),
    read: () => decoder.readMessage(data),
  }));
  return {
    messages,
    start: Number(first / 1000000n) / 1000,
    duration: messages[messages.length - 1]!.at,
  };
}
