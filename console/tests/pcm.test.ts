import { describe, expect, it } from 'vitest';
import { Chunker, floatToPcm16, pcm16ToFloat, Resampler, rms } from '../src/audio/pcm';
import { MicError, micErrorKind } from '../src/audio/recorder';

const tone = (frequency: number, rate: number, seconds: number) =>
  Float32Array.from({ length: Math.round(rate * seconds) }, (_, i) =>
    Math.sin((2 * Math.PI * frequency * i) / rate),
  );

/** Feeds the signal in worklet-sized blocks, as the recorder does. */
function resample(input: Float32Array, rate: number): Float32Array {
  const resampler = new Resampler(rate);
  const out: number[] = [];
  for (let i = 0; i < input.length; i += 128) {
    out.push(...resampler.process(input.subarray(i, i + 128)));
  }
  out.push(...resampler.flush());
  return Float32Array.from(out);
}

describe('resampling to 16 kHz', () => {
  it.each([48000, 44100, 16000])('keeps duration and a 440 Hz tone from %i Hz', (rate) => {
    const out = resample(tone(440, rate, 1), rate);
    expect(Math.abs(out.length - 16000)).toBeLessThanOrEqual(2);
    const expected = tone(440, 16000, 1);
    let worst = 0;
    for (let i = 100; i < 15900; i++) worst = Math.max(worst, Math.abs(out[i]! - expected[i]!));
    expect(worst).toBeLessThan(0.02);
  });

  it('suppresses content above the new Nyquist frequency instead of aliasing it', () => {
    const out = resample(tone(12000, 48000, 0.5), 48000);
    expect(rms(out.subarray(100, out.length - 100))).toBeLessThan(0.02);
  });

  it('keeps DC level across block boundaries', () => {
    const out = resample(new Float32Array(4800).fill(0.5), 48000);
    for (const sample of out.subarray(40, out.length - 40)) expect(sample).toBeCloseTo(0.5, 3);
  });
});

describe('PCM encoding', () => {
  it('scales and clips to int16', () => {
    expect([...floatToPcm16(Float32Array.of(0, 1, -1, 2, -2, 0.5))]).toEqual([
      0, 32767, -32768, 32767, -32768, 16384,
    ]);
  });

  it('converts back for playback', () => {
    expect([...pcm16ToFloat([0, -32768, 16384])]).toEqual([0, -1, 0.5]);
  });

  it('emits fixed chunks and marks only the final one as last', () => {
    const chunks: [number, boolean][] = [];
    const chunker = new Chunker(4, (chunk, last) => chunks.push([chunk.length, last]));
    chunker.push(new Int16Array(3));
    chunker.push(new Int16Array(7));
    chunker.finish();
    expect(chunks).toEqual([
      [4, false],
      [4, false],
      [2, true],
    ]);
  });

  it('still sends an end marker when nothing is left over', () => {
    const chunks: [number, boolean][] = [];
    const chunker = new Chunker(2, (chunk, last) => chunks.push([chunk.length, last]));
    chunker.push(new Int16Array(2));
    chunker.finish();
    expect(chunks.at(-1)).toEqual([0, true]);
  });
});

describe('microphone errors', () => {
  it('explains a denied permission', () => {
    const denied = Object.assign(new Error('x'), { name: 'NotAllowedError' });
    expect(micErrorKind(denied)).toBe('denied');
    expect(new MicError('denied').message).toMatch(/denied.*type commands/);
    expect(micErrorKind(Object.assign(new Error(), { name: 'NotFoundError' }))).toBe('missing');
    expect(micErrorKind('?')).toBe('failed');
  });
});
