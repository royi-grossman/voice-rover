export const TARGET_RATE = 16000;

/**
 * Streaming windowed-sinc resampler. Low-pass filtering below the output Nyquist frequency keeps
 * high-frequency microphone noise from aliasing into the speech band.
 */
export class Resampler {
  private readonly step: number;
  private readonly cutoff: number;
  private readonly half: number;
  private buffer: Float32Array;
  /** Position of the next output sample, in input samples, relative to the start of `buffer`. */
  private position: number;

  constructor(
    readonly inputRate: number,
    readonly outputRate: number = TARGET_RATE,
  ) {
    this.step = inputRate / outputRate;
    this.cutoff = Math.min(1, outputRate / inputRate) * 0.92;
    this.half = Math.ceil(8 / this.cutoff);
    this.buffer = new Float32Array(this.half);
    this.position = this.half;
  }

  process(input: Float32Array): Float32Array {
    const joined = new Float32Array(this.buffer.length + input.length);
    joined.set(this.buffer);
    joined.set(input, this.buffer.length);

    const out: number[] = [];
    let t = this.position;
    while (t + this.half < joined.length) {
      out.push(this.sample(joined, t));
      t += this.step;
    }
    const keep = Math.max(0, Math.floor(t) - this.half);
    this.buffer = joined.slice(keep);
    this.position = t - keep;
    return Float32Array.from(out);
  }

  /** Emits the samples still held back by the filter. */
  flush(): Float32Array {
    return this.process(new Float32Array(this.half));
  }

  private sample(data: Float32Array, t: number): number {
    const first = Math.ceil(t - this.half);
    let sum = 0;
    let weight = 0;
    for (let i = first; i <= t + this.half; i++) {
      const x = i - t;
      const arg = Math.PI * this.cutoff * x;
      const sinc = arg === 0 ? 1 : Math.sin(arg) / arg;
      const window = 0.5 + 0.5 * Math.cos((Math.PI * x) / (this.half + 1));
      const w = sinc * window;
      sum += (data[i] ?? 0) * w;
      weight += w;
    }
    return sum / weight;
  }
}

export function floatToPcm16(samples: Float32Array): Int16Array {
  const out = new Int16Array(samples.length);
  for (let i = 0; i < samples.length; i++) {
    const s = Math.max(-1, Math.min(1, samples[i]!));
    out[i] = Math.round(s < 0 ? s * 0x8000 : s * 0x7fff);
  }
  return out;
}

export function pcm16ToFloat(samples: ArrayLike<number>): Float32Array<ArrayBuffer> {
  const out = new Float32Array(samples.length);
  for (let i = 0; i < samples.length; i++) out[i] = samples[i]! / 0x8000;
  return out;
}

/** Collects samples and hands them out in fixed-size chunks. */
export class Chunker {
  private pending: number[] = [];

  constructor(
    private readonly size: number,
    private readonly emit: (chunk: Int16Array, last: boolean) => void,
  ) {}

  push(samples: Int16Array): void {
    for (const s of samples) this.pending.push(s);
    while (this.pending.length >= this.size) {
      this.emit(Int16Array.from(this.pending.splice(0, this.size)), false);
    }
  }

  /** Sends whatever is left, possibly nothing, marked as the end of the utterance. */
  finish(): void {
    this.emit(Int16Array.from(this.pending), true);
    this.pending = [];
  }
}

export function rms(samples: Float32Array): number {
  let sum = 0;
  for (const s of samples) sum += s * s;
  return samples.length ? Math.sqrt(sum / samples.length) : 0;
}
