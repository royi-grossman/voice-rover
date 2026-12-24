import type { AudioChunk } from '../ros/types';
import { pcm16ToFloat } from './pcm';

/** Plays the robot's speech, scheduling successive chunks back to back. */
export class Player {
  private context: AudioContext | null = null;
  private readonly sources = new Set<AudioBufferSourceNode>();
  private nextStart = 0;
  muted = false;

  setMuted(muted: boolean): void {
    this.muted = muted;
    if (muted) this.hush();
  }

  /** Browsers only allow sound after a user gesture; call this from one. */
  unlock(): void {
    this.context ??= new AudioContext();
    if (this.context.state === 'suspended') void this.context.resume();
  }

  play(chunk: AudioChunk): void {
    const context = this.context;
    if (this.muted || context?.state !== 'running' || chunk.samples.length === 0) return;
    const buffer = context.createBuffer(1, chunk.samples.length, chunk.sample_rate);
    buffer.copyToChannel(pcm16ToFloat(chunk.samples), 0);
    const source = context.createBufferSource();
    source.buffer = buffer;
    source.connect(context.destination);
    source.onended = () => this.sources.delete(source);
    this.nextStart = Math.max(this.nextStart, context.currentTime + 0.05);
    source.start(this.nextStart);
    this.nextStart += buffer.duration;
    this.sources.add(source);
  }

  /** Silences the robot, for example while the operator is talking. */
  hush(): void {
    for (const source of this.sources) source.stop();
    this.sources.clear();
    this.nextStart = 0;
  }
}
