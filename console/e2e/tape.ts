/** A small MCAP file as rosbag2 writes it, for the tests of the replay. */
import { parse } from '@foxglove/rosmsg';
import { MessageWriter } from '@foxglove/rosmsg2-serialization';
import { McapWriter } from '@mcap/core';

const STRING = 'string data';

/** One "said" sentence for each entry, at that many seconds. */
export async function sayings(entries: [number, string][]): Promise<Uint8Array> {
  const parts: Uint8Array[] = [];
  let size = 0n;
  const writer = new McapWriter({
    // A chunk for each message, as a long recording has many.
    chunkSize: 1,
    writable: {
      position: () => size,
      write: (bytes) => {
        parts.push(bytes.slice());
        size += BigInt(bytes.byteLength);
        return Promise.resolve();
      },
    },
  });
  await writer.start({ profile: 'ros2', library: 'test' });
  const schemaId = await writer.registerSchema({
    name: 'std_msgs/msg/String',
    encoding: 'ros2msg',
    data: new TextEncoder().encode(STRING),
  });
  const channelId = await writer.registerChannel({
    schemaId,
    topic: '/voice/say',
    messageEncoding: 'cdr',
    metadata: new Map(),
  });
  const message = new MessageWriter(parse(STRING, { ros2: true }));
  for (const [sequence, [seconds, data]] of entries.entries()) {
    const time = BigInt(Math.round((1000 + seconds) * 1000)) * 1000000n;
    const bytes = message.writeMessage({ data });
    await writer.addMessage({
      channelId,
      sequence,
      logTime: time,
      publishTime: time,
      data: bytes,
    });
  }
  await writer.end();
  const file = new Uint8Array(Number(size));
  let at = 0;
  for (const part of parts) {
    file.set(part, at);
    at += part.byteLength;
  }
  return file;
}
