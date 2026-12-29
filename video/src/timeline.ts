// Pure time mapping: the edit's anchor expressions -> shots in frames -> sim time, audio, captions.

export const FPS = 30;

export type Anchors = Record<string, number>;

export interface Utterance {
  who: 'operator' | 'robot';
  wav: string;
  text: string;
  action?: number;
  place?: string;
  /** Sim time of the first and last audible sample. */
  start: number;
  end: number;
  /** The audible part of the wav file, in seconds. */
  wav_start_s: number;
  wav_end_s: number;
}

export interface Rect {
  x: number;
  y: number;
  w: number;
  h: number;
}

export interface Pane {
  source: 'chase' | 'overview' | 'aisle' | 'dock' | 'sign' | 'robot' | 'map' | 'console' | 'clip';
  rect: Rect;
  tag?: string;
}

/** A film of another run, in <run>/extra/<name>/: clip.mp4, clip.json and perhaps sound.wav. */
export interface Extra {
  fps: number;
  /** Seconds of the clip at which something happened. */
  moments: Anchors;
  /** What was said: seconds of the clip, "Person: ..." or "Robot: ...". */
  words?: [number, string][];
}

export interface Label {
  text: string;
  detail?: string;
  /** Seconds into the shot, or an anchor expression. */
  from: number | string;
  to?: number | string;
}

export interface ShotSpec {
  id: string;
  layout: 'full' | 'split' | 'console' | 'diagram' | 'results' | 'end';
  from?: string;
  to?: string;
  /** Wanted length in seconds. Footage with from/to is sped up by a whole factor to fit it. */
  duration?: number;
  panes?: Pane[];
  heading?: string;
  title?: { text: string; note?: string };
  labels?: Label[];
  /** The name of an extra film. from/to are then its moments ("delivery.order"), not the run's. */
  clip?: string;
  /** Show the measured stop reaction once the robot stands. */
  reaction?: boolean;
}

export interface Shot extends ShotSpec {
  /** First output frame and number of frames. */
  first: number;
  frames: number;
  /** Sim time of the first frame and the speed-up; speed 0 for graphics. */
  simFrom: number;
  speed: number;
}

export function resolve(expression: string, anchors: Anchors): number {
  const match = /^\s*([a-z_]+(?:\.[a-z_]+)+)\s*(?:([+-])\s*(\d+(?:\.\d+)?))?\s*$/i.exec(expression);
  if (!match) throw new Error(`bad anchor expression "${expression}"`);
  const [, name, sign, offset] = match;
  const base = anchors[name!];
  if (base === undefined) {
    throw new Error(`the run has no moment "${name}" (it has: ${Object.keys(anchors).join(', ')})`);
  }
  return base + (offset ? Number(offset) * (sign === '-' ? -1 : 1) : 0);
}

export function planShots(specs: ShotSpec[], anchors: Anchors): Shot[] {
  let first = 0;
  return specs.map((spec) => {
    let simFrom = 0;
    let speed = 0;
    let frames = 0;
    if (spec.from && spec.to) {
      const [start, end] = spec.clip ? [`${spec.clip}.start`, `${spec.clip}.end`] : ['run.start', 'run.end'];
      simFrom = Math.max(resolve(spec.from, anchors), anchors[start] ?? -Infinity);
      const simTo = Math.min(resolve(spec.to, anchors), anchors[end] ?? Infinity);
      if (simTo - simFrom < 0.5) throw new Error(`shot ${spec.id}: empty range`);
      speed = 1;
      if (spec.duration) {
        const ratio = (simTo - simFrom) / spec.duration;
        // A barely faster shot looks like a mistake: show the end of it in real time instead.
        if (ratio >= 1.5) speed = Math.round(ratio);
        else simFrom = Math.max(simFrom, simTo - spec.duration);
      }
      frames = Math.floor(((simTo - simFrom) / speed) * FPS + 1e-6);
    } else {
      if (!spec.duration) throw new Error(`shot ${spec.id}: needs from/to or duration`);
      frames = Math.round(spec.duration * FPS);
    }
    const shot: Shot = { ...spec, first, frames, simFrom, speed };
    first += frames;
    return shot;
  });
}

export const simTime = (shot: Shot, frame: number): number =>
  shot.simFrom + (frame * shot.speed) / FPS;

/** Output time in seconds of a sim time inside a footage shot. */
export const outTime = (shot: Shot, sim: number): number =>
  shot.first / FPS + (sim - shot.simFrom) / shot.speed;

export const simEnd = (shot: Shot): number => simTime(shot, shot.frames);

/** The source frame of a video that starts at simStart and holds fps frames per sim second. */
export const sourceFrame = (sim: number, simStart: number, fps: number, count: number): number =>
  Math.min(count - 1, Math.max(0, Math.round((sim - simStart) * fps)));

export interface Placed {
  utterance: Utterance;
  at: number;
  seconds: number;
}

export interface Caption {
  who: Utterance['who'];
  text: string;
  start: number;
  end: number;
}

const sentence = (text: string): string => {
  const t = text.trim();
  if (!t) return t;
  const capital = t[0]!.toUpperCase() + t.slice(1).replace(/\barea ([a-d])\b/gi, (_, l: string) => {
    return `area ${l.toUpperCase()}`;
  });
  return /[.!?]$/.test(capital) ? capital : `${capital}.`;
};

/** What is said in a shot of an extra film. In a sped up shot only the robot is quoted. */
export function clipCaptions(shot: Shot, words: [number, string][]): Caption[] {
  return words.flatMap(([t, line]) => {
    const said = /^(Person|Robot): (.+)$/.exec(line);
    if (!said || t < shot.simFrom || t >= simEnd(shot)) return [];
    const who = said[1] === 'Robot' ? 'robot' : 'operator';
    if (shot.speed > 1 && who === 'operator') return [];
    const start = outTime(shot, t);
    const last = (shot.first + shot.frames) / FPS;
    return [{ who, text: sentence(said[2]!), start, end: Math.min(last, start + Math.max(2.2, said[2]!.length * 0.065)) }];
  });
}

/** Speech is heard only in real time shots; sped up shots caption what the robot reports. */
export function schedule(shots: Shot[], speech: Utterance[], extras: Record<string, Extra> = {}) {
  const audio: Placed[] = [];
  const captions: Caption[] = [];
  const used = new Set<Utterance>();
  let audioFree = 0;
  const total = shots.reduce((n, s) => n + s.frames, 0) / FPS;
  for (const shot of shots) {
    if (!shot.speed) continue;
    if (shot.clip) {
      captions.push(...clipCaptions(shot, extras[shot.clip]?.words ?? []));
      continue;
    }
    const from = shot.simFrom;
    const to = simEnd(shot);
    for (const u of speech) {
      // The operator is anchored by the end of the sentence (a stop must line up), the robot by
      // the start.
      const anchor = u.who === 'operator' ? u.end : u.start;
      if (anchor < from || anchor >= to || !u.text) continue;
      const seconds = u.wav_end_s - u.wav_start_s;
      if (shot.speed === 1 && !used.has(u)) {
        used.add(u);
        const wanted = u.who === 'operator' ? outTime(shot, u.end) - seconds : outTime(shot, u.start);
        const at = Math.max(wanted, audioFree, shot.first / FPS);
        audio.push({ utterance: u, at, seconds });
        audioFree = at + seconds + 0.1;
        captions.push({ who: u.who, text: sentence(u.text), start: at, end: at + Math.max(1.6, seconds + 0.5) });
      } else if (shot.speed > 1 && u.who === 'robot') {
        const at = outTime(shot, u.start);
        const end = Math.min(at + 2.4, (shot.first + shot.frames) / FPS);
        captions.push({ who: u.who, text: sentence(u.text), start: at, end });
      }
    }
  }
  captions.sort((a, b) => a.start - b.start);
  captions.forEach((c, i) => {
    const next = captions[i + 1];
    c.end = Math.min(c.end, total, next ? next.start - 0.04 : Infinity);
  });
  return { audio, captions: captions.filter((c) => c.end - c.start > 0.4) };
}

const stamp = (t: number): string => {
  const ms = Math.round(t * 1000);
  const two = (n: number) => String(n).padStart(2, '0');
  return `${two(Math.floor(ms / 3600000))}:${two(Math.floor(ms / 60000) % 60)}:${two(
    Math.floor(ms / 1000) % 60,
  )},${String(ms % 1000).padStart(3, '0')}`;
};

export const toSrt = (captions: Caption[]): string =>
  captions
    .map(
      (c, i) =>
        `${i + 1}\n${stamp(c.start)} --> ${stamp(c.end)}\n${c.who === 'robot' ? 'Robot' : 'Operator'}: ${c.text}\n`,
    )
    .join('\n');
