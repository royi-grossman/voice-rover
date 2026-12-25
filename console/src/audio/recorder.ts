import { Chunker, floatToPcm16, Resampler, rms, TARGET_RATE } from './pcm';

const CHUNK_SAMPLES = TARGET_RATE / 10;

export interface Recording {
  /** Stops the microphone and sends the final chunk. */
  stop(): void;
  /** Stops the microphone without the final chunk, so the robot discards the recording. */
  cancel(): void;
}

export type MicErrorKind = 'denied' | 'missing' | 'insecure' | 'failed';

export class MicError extends Error {
  constructor(readonly kind: MicErrorKind) {
    super(MIC_MESSAGES[kind]);
  }
}

export const MIC_MESSAGES: Record<MicErrorKind, string> = {
  denied:
    'Microphone access was denied. Allow it from the address bar (site permissions), then try again. You can still type commands.',
  missing: 'No microphone was found. Connect one, or type commands instead.',
  insecure:
    'The browser only allows the microphone on https or localhost. Open the console on localhost, or type commands.',
  failed: 'The microphone could not be started. Another application may be using it.',
};

export function micErrorKind(error: unknown): MicErrorKind {
  const name = error instanceof Error ? error.name : '';
  if (name === 'NotAllowedError' || name === 'SecurityError') return 'denied';
  if (name === 'NotFoundError' || name === 'OverconstrainedError') return 'missing';
  return 'failed';
}

export async function startRecording(
  send: (samples: Int16Array, sampleRate: number, last: boolean) => void,
  onLevel: (level: number) => void,
): Promise<Recording> {
  if (!('mediaDevices' in navigator) || !window.isSecureContext) throw new MicError('insecure');
  let stream: MediaStream | undefined;
  let context: AudioContext | undefined;
  const release = () => {
    stream?.getTracks().forEach((track) => {
      track.stop();
    });
    void context?.close();
  };
  try {
    stream = await navigator.mediaDevices.getUserMedia({
      audio: { channelCount: 1, echoCancellation: true, noiseSuppression: true },
    });
    context = new AudioContext();
    await context.audioWorklet.addModule(`${import.meta.env.BASE_URL}recorder-worklet.js`);
    const source = context.createMediaStreamSource(stream);
    const node = new AudioWorkletNode(context, 'recorder', { numberOfOutputs: 0 });
    const resampler = new Resampler(context.sampleRate);
    const chunker = new Chunker(CHUNK_SAMPLES, (chunk, last) => {
      send(chunk, TARGET_RATE, last);
    });
    let done = false;
    node.port.onmessage = (event: MessageEvent<Float32Array>) => {
      if (done) return;
      onLevel(rms(event.data));
      chunker.push(floatToPcm16(resampler.process(event.data)));
    };
    source.connect(node);
    await context.resume();
    return {
      stop() {
        if (done) return;
        done = true;
        chunker.push(floatToPcm16(resampler.flush()));
        chunker.finish();
        release();
      },
      cancel() {
        if (done) return;
        done = true;
        release();
      },
    };
  } catch (error) {
    release();
    throw new MicError(micErrorKind(error));
  }
}
