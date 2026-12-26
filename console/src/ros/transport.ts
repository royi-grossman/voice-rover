import type { TopicMap, TopicName } from './types';

/** silent: the socket still looks open, but the robot has stopped sending. */
export type ConnectionState = 'connecting' | 'open' | 'silent' | 'closed';

export interface ConnectionStatus {
  state: ConnectionState;
  /** Failed attempts since the last successful connection. */
  attempts: number;
}

/** What the console needs from a message bus: rosbridge in production, a simulation in mock mode. */
export interface Transport {
  /** Returns a function that ends it; without readers the robot stops sending the topic. */
  subscribe<T extends TopicName>(topic: T, handler: (msg: TopicMap[T]) => void): () => void;
  /** Returns false when the message could not be sent. Nothing is queued for later. */
  publish<T extends TopicName>(topic: T, msg: TopicMap[T]): boolean;
  onStatus(listener: (status: ConnectionStatus) => void): void;
  connect(): void;
  close(): void;
}
