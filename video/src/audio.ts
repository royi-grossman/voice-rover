// The sound track: recorded operator and robot speech over a synthesised ambient bed (our own
// code, so there is no licence to honour). Deterministic.
import { readFileSync, writeFileSync } from 'node:fs';

export const RATE = 48000;

export function readWav(path: string): { rate: number; samples: Float32Array } {
  const data = readFileSync(path);
  let rate = 0;
  for (let at = 12; at + 8 <= data.length; ) {
    const id = data.toString('ascii', at, at + 4);
    const size = data.readUInt32LE(at + 4);
    if (id === 'fmt ') {
      if (data.readUInt16LE(at + 10) !== 1) throw new Error(`${path}: not mono`);
      rate = data.readUInt32LE(at + 12);
    } else if (id === 'data') {
      const samples = new Float32Array(size / 2);
      for (let i = 0; i < samples.length; i++) samples[i] = data.readInt16LE(at + 8 + 2 * i) / 32768;
      return { rate, samples };
    }
    at += 8 + size + (size & 1);
  }
  throw new Error(`${path}: no audio`);
}

export function writeWav(path: string, channels: Float32Array[]): void {
  const n = channels[0]!.length;
  const count = channels.length;
  const out = Buffer.alloc(44 + n * count * 2);
  out.write('RIFF', 0);
  out.writeUInt32LE(36 + n * count * 2, 4);
  out.write('WAVEfmt ', 8);
  out.writeUInt32LE(16, 16);
  out.writeUInt16LE(1, 20);
  out.writeUInt16LE(count, 22);
  out.writeUInt32LE(RATE, 24);
  out.writeUInt32LE(RATE * count * 2, 28);
  out.writeUInt16LE(count * 2, 32);
  out.writeUInt16LE(16, 34);
  out.write('data', 36);
  out.writeUInt32LE(n * count * 2, 40);
  for (let i = 0; i < n; i++) {
    for (let c = 0; c < count; c++) {
      const v = Math.max(-1, Math.min(1, channels[c]![i]!));
      out.writeInt16LE(Math.round(v * 32767), 44 + (i * count + c) * 2);
    }
  }
  writeFileSync(path, out);
}

/** Windowed sinc resampling, 16 taps each side. */
export function resample(samples: Float32Array, from: number, to: number = RATE): Float32Array {
  if (from === to) return samples;
  const out = new Float32Array(Math.floor((samples.length * to) / from));
  const cutoff = Math.min(1, to / from);
  const taps = 16;
  for (let i = 0; i < out.length; i++) {
    const x = (i * from) / to;
    let sum = 0;
    let weight = 0;
    for (let k = Math.floor(x) - taps + 1; k <= Math.floor(x) + taps; k++) {
      const d = x - k;
      const sinc = d === 0 ? 1 : Math.sin(Math.PI * d * cutoff) / (Math.PI * d * cutoff);
      const w = sinc * (0.5 + 0.5 * Math.cos((Math.PI * d) / taps));
      sum += w * (samples[k] ?? 0);
      weight += w;
    }
    out[i] = sum / weight;
  }
  return out;
}

// Dm9, Bbmaj7, Fmaj7, Cadd9: unhurried, no melody to fight the voices.
const CHORDS = [
  [146.83, 220.0, 261.63, 329.63],
  [116.54, 174.61, 220.0, 293.66],
  [87.31, 174.61, 220.0, 329.63],
  [130.81, 196.0, 293.66, 329.63],
];
const BAR = 7.5;

export function ambientBed(seconds: number): [Float32Array, Float32Array] {
  const n = Math.round(seconds * RATE);
  const left = new Float32Array(n);
  const right = new Float32Array(n);
  const attack = 2.5;
  for (let bar = 0; bar * BAR < seconds; bar++) {
    const chord = CHORDS[bar % CHORDS.length]!;
    const first = Math.round(bar * BAR * RATE);
    const length = Math.min(n - first, Math.round((BAR + attack) * RATE));
    chord.forEach((f, voice) => {
      const gain = voice === 0 ? 0.03 : 0.018;
      for (let i = 0; i < length; i++) {
        const t = i / RATE;
        const env = Math.min(1, t / attack, Math.max(0, (BAR + attack - t) / attack));
        const shimmer = 1 + 0.12 * Math.sin(2 * Math.PI * (0.11 + voice * 0.037) * t + voice);
        const a = gain * env * env * (3 - 2 * env) * shimmer;
        const tone = (detune: number) => {
          const p = 2 * Math.PI * f * detune * (t + bar * BAR);
          return Math.sin(p) + 0.22 * Math.sin(2 * p) + 0.06 * Math.sin(3 * p);
        };
        left[first + i]! += a * tone(1.0018);
        right[first + i]! += a * tone(0.9982);
      }
    });
  }
  return [left, right];
}

/** 1 where the music plays at full level, lower around speech. */
export function duckEnvelope(
  seconds: number,
  spans: { at: number; seconds: number }[],
  depth = 0.3,
): (t: number) => number {
  const attack = 0.25;
  const release = 0.8;
  return (t) => {
    let amount = 0;
    for (const s of spans) {
      const inside = Math.min(1, (t - (s.at - attack)) / attack, (s.at + s.seconds + release - t) / release);
      amount = Math.max(amount, inside);
    }
    const fade = Math.min(1, t / 1.2, Math.max(0, (seconds - t) / 2.5));
    return (1 - (1 - depth) * Math.max(0, amount)) * fade;
  };
}

export function mix(
  seconds: number,
  speech: { at: number; samples: Float32Array }[],
  music = true,
): [Float32Array, Float32Array] {
  const n = Math.round(seconds * RATE);
  const [left, right] = music ? ambientBed(seconds) : [new Float32Array(n), new Float32Array(n)];
  const gain = duckEnvelope(
    seconds,
    speech.map((s) => ({ at: s.at, seconds: s.samples.length / RATE })),
  );
  for (let i = 0; i < n; i++) {
    const g = gain(i / RATE);
    left[i]! *= g;
    right[i]! *= g;
  }
  for (const { at, samples } of speech) {
    let peak = 0;
    for (const v of samples) peak = Math.max(peak, Math.abs(v));
    // Both voices at the same peak level.
    const level = peak > 0 ? 0.6 / peak : 0;
    const first = Math.round(at * RATE);
    for (let i = 0; i < samples.length && first + i < n; i++) {
      if (first + i < 0) continue;
      left[first + i]! += samples[i]! * level;
      right[first + i]! += samples[i]! * level;
    }
  }
  return [left, right];
}
