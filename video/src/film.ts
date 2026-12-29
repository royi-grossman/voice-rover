// Builds the film from one recorded run.
//
//   node src/film.ts make  <runDir>            everything: extract, console, frames, sound, encode
//   node src/film.ts plan  <runDir>            write cameras.sh: the camera passes the edit needs
//   node src/film.ts stills <runDir> [--every 3]   contact sheets only, much faster
import { execFileSync, spawnSync } from 'node:child_process';
import {
  copyFileSync, existsSync, mkdirSync, readFileSync, readdirSync, rmSync, statSync, writeFileSync,
} from 'node:fs';
import os from 'node:os';
import { basename, join, relative, resolve } from 'node:path';
import { chromium, type Browser } from 'playwright';
import { END_CARD, RESULTS, SHOTS } from '../edit.ts';
import { RATE, mix, readWav, resample, writeWav } from './audio.ts';
import { captureConsole, readFeed, type Message } from './console.ts';
import { ffmpeg, VIDEO } from './ffmpeg.ts';
import {
  FPS, outTime, planShots, schedule, simTime, sourceFrame, toSrt,
  type Anchors, type Caption, type Extra, type Pane, type Shot, type Utterance,
} from './timeline.ts';

const REPO = resolve(VIDEO, '..');
const PYTHON = join(VIDEO, '.venv', os.platform() === 'win32' ? 'Scripts/python.exe' : 'bin/python');
const CAMERAS = ['chase', 'overview', 'aisle', 'dock', 'sign'];

interface Events {
  synthetic: boolean;
  state_start: number | null;
  speech: Utterance[];
  anchors: Anchors;
  metrics: { distance_m: number; stop_reaction_s: number | null };
  report: { steps?: { step: string; reaction_s?: number }[] } | null;
  robot_frames: [number, string][];
  extras: Record<string, Extra>;
  detections: { t: number; tags: { label: string; corners: number[][] }[] }[];
}

interface CameraSource {
  shot: string;
  camera: string;
  file: string;
  simStart: number;
  fps: number;
}

/** Chromium and this process stay out of the way of the simulator. FILM_CORES=0 lifts it. */
function beGentle() {
  os.setPriority(os.constants.priority.PRIORITY_BELOW_NORMAL);
  const cores = Number(process.env['FILM_CORES'] ?? 1);
  if (cores > 0 && os.platform() === 'win32') {
    const mask = ((1 << cores) - 1) << 4;
    execFileSync('powershell', ['-NoProfile', '-Command', `(Get-Process -Id ${process.pid}).ProcessorAffinity=${mask}`]);
  }
}

const rel = (path: string) => relative(VIDEO, path).replaceAll('\\', '/');
const num = (k: number) => String(k).padStart(5, '0');

function loadRun(run: string): Events {
  const derived = join(run, 'derived', 'events.json');
  const inputs = ['run.mcap', 'state.jsonl', 'report.json'].map((f) => join(run, f)).filter(existsSync);
  inputs.push(join(VIDEO, 'py', 'extract.py'));
  const newest = Math.max(...inputs.map((f) => statSync(f).mtimeMs));
  if (!existsSync(derived) || statSync(derived).mtimeMs < newest) {
    execFileSync(PYTHON, [join(VIDEO, 'py', 'extract.py'), run], { stdio: 'inherit' });
  }
  const events = JSON.parse(readFileSync(derived, 'utf8')) as Events;
  events.extras = loadExtras(run);
  for (const [name, extra] of Object.entries(events.extras)) {
    for (const [moment, t] of Object.entries(extra.moments)) events.anchors[`${name}.${moment}`] = t;
  }
  return events;
}

function loadExtras(run: string): Record<string, Extra> {
  const folder = join(run, 'extra');
  const names = existsSync(folder) ? readdirSync(folder).filter((n) => existsSync(join(folder, n, 'clip.json'))) : [];
  return Object.fromEntries(names.map((n) => [n, JSON.parse(readFileSync(join(folder, n, 'clip.json'), 'utf8')) as Extra]));
}

const cameraIndex = (run: string): CameraSource[] => {
  const path = join(run, 'cameras', 'index.json');
  return existsSync(path) ? (JSON.parse(readFileSync(path, 'utf8')) as CameraSource[]) : [];
};

/** The film_render commands for exactly the frames the edit shows. */
function plan(run: string, events: Events) {
  const shots = planShots(SHOTS, events.anchors);
  const inside = relative(REPO, run).replaceAll('\\', '/');
  if (events.state_start === null) throw new Error('state.jsonl (film_record) is missing');
  const sources: CameraSource[] = [];
  const lines = ['#!/usr/bin/env bash', '# From the repository root. Add GPU=1 for GPU rendering.', 'set -e', 'export MSYS_NO_PATHCONV=1',
    'DC="docker compose -f compose.yaml ${GPU:+-f compose.gpu.yaml}"'];
  let total = 0;
  for (const shot of shots) {
    for (const pane of shot.panes ?? []) {
      if (!CAMERAS.includes(pane.source)) continue;
      const fps = FPS / shot.speed;
      const out = `${inside}/cameras/${shot.id}`;
      // Half a frame of margin, so that rounding cannot lose the last frame.
      const duration = (shot.frames + 0.5) / fps;
      lines.push(
        `$DC run --rm dev ros2 run rover_gazebo film_render ${inside}/state.jsonl ${out} --arm --cameras ${pane.source} --start ${(shot.simFrom - events.state_start).toFixed(4)} --duration ${duration.toFixed(4)} --fps ${fps}`,
      );
      sources.push({ shot: shot.id, camera: pane.source, file: `${shot.id}/${pane.source}.mp4`, simStart: shot.simFrom, fps });
      total += shot.frames;
    }
  }
  mkdirSync(join(run, 'cameras'), { recursive: true });
  writeFileSync(join(run, 'cameras', 'index.json'), JSON.stringify(sources, null, 2));
  writeFileSync(join(run, 'cameras', 'render.sh'), `${lines.join('\n')}\n`);
  console.log(`${sources.length} camera passes, ${total} frames (about ${Math.ceil(total / 4 / 60 + sources.length / 2)} min on the GPU): bash ${inside}/cameras/render.sh`);
}

function resultCards(synthetic: boolean) {
  return RESULTS.cards.map((card) => {
    const path = join(REPO, card.file);
    const tracked = spawnSync('git', ['ls-files', '--error-unmatch', card.file], { cwd: REPO }).status === 0;
    if (synthetic) {
      // A dry run may only quote what is already committed; the rest stays visibly empty.
      if (!tracked) return { value: '—', label: card.label };
    } else if (!tracked) {
      throw new Error(`${card.file} must be committed before its numbers go on screen`);
    }
    const data = JSON.parse(readFileSync(path, 'utf8')) as unknown;
    const values = card.pointers.map((pointer) => {
      let v: unknown = data;
      for (const key of pointer.slice(1).split('/')) v = (v as Record<string, unknown>)?.[key];
      if (v === undefined) throw new Error(`${card.file} has no ${pointer}`);
      return 'counted' in card ? (/\((.+)\)/.exec(String(v))?.[1] ?? String(v)) : String(v);
    });
    return { value: card.value.replace(/\{(\d)\}/g, (_, i: string) => values[Number(i)]!), label: card.label };
  });
}

/** Where the pictures of a pane come from, one per output frame. */
async function paneSource(
  run: string, work: string, events: Events, shot: Shot, pane: Pane, frames: number[],
  console_: () => Promise<{ browser: Browser; feed: Message[] }>,
): Promise<(k: number) => Record<string, unknown>> {
  const url = (path: string) => `/f/${rel(path)}`;
  const base = { rect: pane.rect, tag: pane.tag, kind: pane.source };
  if (pane.source === 'map' || pane.source === 'console') {
    const out = join(work, 'console', `${shot.id}-${pane.source}`);
    const feedFile = join(run, 'derived', 'console.jsonl');
    const dist = join(REPO, 'console', 'dist');
    const key = JSON.stringify([shot.simFrom, shot.speed, pane.rect, frames, statSync(feedFile).mtimeMs, statSync(join(dist, 'index.html')).mtimeMs]);
    const stamp = join(out, 'key.json');
    if (!existsSync(stamp) || readFileSync(stamp, 'utf8') !== key) {
      rmSync(out, { recursive: true, force: true });
      const { browser, feed } = await console_();
      await captureConsole(browser, dist, feed, shot, pane.source, pane.rect, frames, out);
      writeFileSync(stamp, key);
    }
    return (k) => ({ ...base, src: url(join(out, `${num(k)}.jpg`)) });
  }
  if (pane.source === 'robot') {
    const times = events.robot_frames.map((f) => f[0]);
    return (k) => {
      const sim = simTime(shot, k);
      let i = times.findLastIndex((t) => t <= sim);
      if (i < 0) i = 0;
      const seen = events.detections.find((d) => Math.abs(d.t - times[i]!) < 0.15);
      return { ...base, src: url(join(run, 'derived', events.robot_frames[i]![1])), boxes: seen?.tags, size: [640, 480] };
    };
  }
  if (pane.source === 'clip') {
    const extra = shot.clip ? events.extras[shot.clip] : undefined;
    if (!extra) throw new Error(`shot ${shot.id}: no film in extra/${shot.clip}`);
    const video = join(run, 'extra', shot.clip!, 'clip.mp4');
    const out = join(work, 'camera', `${shot.id}-clip`);
    rmSync(out, { recursive: true, force: true });
    mkdirSync(out, { recursive: true });
    const seconds = (shot.frames / FPS) * shot.speed + 0.2;
    ffmpeg(['-ss', shot.simFrom.toFixed(3), '-t', seconds.toFixed(3), '-i', rel(video), '-r', String(Math.min(extra.fps, FPS / shot.speed)), '-start_number', '0', '-q:v', '2', `${rel(out)}/%05d.jpg`]);
    const count = readdirSync(out).length;
    const fps = Math.min(extra.fps, FPS / shot.speed);
    return (k) => ({ ...base, src: url(join(out, `${num(sourceFrame(simTime(shot, k), shot.simFrom, fps, count))}.jpg`)) });
  }
  const source = cameraIndex(run).find((c) => c.shot === shot.id && c.camera === pane.source);
  const video = source && join(run, 'cameras', source.file);
  if (source && video && existsSync(video)) {
    const out = join(work, 'camera', `${shot.id}-${pane.source}`);
    if (!existsSync(out) || statSync(out).mtimeMs < statSync(video).mtimeMs) {
      rmSync(out, { recursive: true, force: true });
      mkdirSync(out, { recursive: true });
      ffmpeg(['-i', rel(video), '-fps_mode', 'passthrough', '-start_number', '0', '-q:v', '2', `${rel(out)}/%05d.jpg`]);
    }
    const count = readdirSync(out).length;
    const wanted = Math.floor((shot.frames / FPS) * shot.speed * source.fps) - 2;
    if (count < wanted) throw new Error(`${video} is too short (${count} frames): run plan and render.sh again`);
    return (k) => ({ ...base, src: url(join(out, `${num(sourceFrame(simTime(shot, k), source.simStart, source.fps, count))}.jpg`)) });
  }
  const still = join(run, 'stills', `${pane.source}.png`);
  if (!events.synthetic || !existsSync(still)) {
    throw new Error(`no ${pane.source} footage for shot ${shot.id}: node src/film.ts plan, then cameras/render.sh`);
  }
  return (k) => ({ ...base, src: url(still), zoom: Math.round((1.02 + (0.05 * k) / shot.frames) * 2000) / 2000 });
}

const ramp = (t: number, from: number, to: number, edge = 0.25) =>
  Math.round(Math.max(0, Math.min(1, (t - from) / edge, (to - t) / edge)) * 50) / 50;

/** Everything drawn over and around the footage at frame k of a shot. */
function overlay(shot: Shot, k: number, events: Events, captions: Caption[], cards: unknown) {
  const t = (shot.first + k) / FPS;
  const local = k / FPS;
  const length = shot.frames / FPS;
  const state: Record<string, unknown> = { layout: shot.layout, watermark: events.synthetic };
  if (shot.heading) state['heading'] = shot.heading;
  if (shot.speed > 1) state['badge'] = shot.speed;
  state['labels'] = (shot.labels ?? []).flatMap((l) => {
    const at = (v: number | string) => (typeof v === 'number' ? v : outTime(shot, events.anchors[v]!) - shot.first / FPS);
    const a = ramp(local, at(l.from), l.to === undefined ? length + 1 : at(l.to), 0.35);
    return a > 0 ? [{ text: l.text, detail: l.detail, a }] : [];
  });
  if (shot.title) state['title'] = { ...shot.title, a: ramp(local, 0.15, length + 1, 0.5) };
  if (shot.reaction) {
    const measured = events.report?.steps?.find((s) => s.reaction_s !== undefined)?.reaction_s ?? events.metrics.stop_reaction_s;
    const at = outTime(shot, events.anchors['stop.still']!) - shot.first / FPS;
    if (measured !== null && local >= at) {
      state['chip'] = { value: `${measured.toFixed(2)} s`, text: 'from the word to standing still', a: ramp(local, at, length + 1) };
    }
  }
  const caption = captions.find((c) => t >= c.start && t < c.end);
  if (caption) state['caption'] = { who: caption.who, text: caption.text, a: ramp(t, caption.start - 0.04, caption.end + 0.04, 0.16) };
  if (shot.layout === 'diagram') state['graphic'] = { type: 'diagram', p: local };
  if (shot.layout === 'results') state['graphic'] = { type: 'results', p: Math.min(local, 2), heading: RESULTS.heading, cards };
  if (shot.layout === 'end') state['graphic'] = { type: 'end', p: Math.min(local, 0.5), card: END_CARD };
  // Cuts between footage are straight; graphics and the start and end go through black.
  const graphic = !shot.speed;
  let fade = 0;
  if (graphic) fade = 1 - Math.min(1, (local + 0.04) / 0.3, shot.layout === 'end' ? 1 : (length - local) / 0.3);
  if (shot.first === 0) fade = Math.max(fade, 1 - (local + 0.1) / 0.4);
  if (shot.layout === 'end') fade = Math.max(fade, 1 - (length - local) / 0.5);
  state['fade'] = Math.round(Math.max(0, Math.min(1, fade)) * 50) / 50;
  return state;
}

async function compose(run: string, every: number | null) {
  const events = loadRun(run);
  const shots = planShots(SHOTS, events.anchors);
  const total = shots.reduce((n, s) => n + s.frames, 0);
  const { audio, captions } = schedule(shots, events.speech, events.extras);
  const cards = resultCards(events.synthetic);
  const name = basename(run);
  const work = join(VIDEO, 'build', name);
  const out = join(work, every ? 'stills' : 'frames');
  rmSync(out, { recursive: true, force: true });
  mkdirSync(out, { recursive: true });
  console.log(`${shots.length} shots, ${(total / FPS).toFixed(1)} s: ${shots.map((s) => `${s.id} ${(s.frames / FPS).toFixed(1)}${s.speed > 1 ? `@${s.speed}x` : ''}`).join(', ')}`);

  beGentle();
  const browser = await chromium.launch({ args: ['--disable-gpu', '--force-color-profile=srgb', '--hide-scrollbars'] });
  let feed: Message[] | null = null;
  const consoleInput = async () => ({ browser, feed: (feed ??= await readFeed(join(run, 'derived', 'console.jsonl'))) });
  try {
    const page = await browser.newPage({ viewport: { width: 1920, height: 1080 } });
    const errors: string[] = [];
    page.on('pageerror', (e) => errors.push(e.message));
    const types: Record<string, string> = { html: 'text/html', js: 'text/javascript', css: 'text/css', jpg: 'image/jpeg', png: 'image/png', woff2: 'font/woff2' };
    await page.route('http://film.local/**', (route) => {
      const path = decodeURIComponent(new URL(route.request().url()).pathname);
      const [, root, ...rest] = path.split('/');
      const roots: Record<string, string> = { page: join(VIDEO, 'src', 'page'), f: VIDEO, fonts: join(VIDEO, 'node_modules', '@fontsource-variable') };
      const file = join(roots[root!] ?? VIDEO, ...rest);
      if (!existsSync(file)) return route.fulfill({ status: 404 });
      return route.fulfill({ body: readFileSync(file), contentType: types[file.split('.').pop()!] ?? 'application/octet-stream' });
    });
    await page.goto('http://film.local/page/index.html');
    await page.waitForFunction(() => 'draw' in window);

    let previous = '';
    let shown = '';
    for (const shot of shots) {
      const frames: number[] = [];
      for (let k = 0; k < shot.frames; k++) {
        if (!every || (shot.first + k) % Math.round(every * FPS) === Math.round(FPS * 1.5)) frames.push(k);
      }
      if (!frames.length) continue;
      const sources = [];
      for (const pane of shot.panes ?? []) sources.push(await paneSource(run, work, events, shot, pane, frames, consoleInput));
      for (const k of frames) {
        const state = { ...overlay(shot, k, events, captions, cards), panes: sources.map((s) => s(k)) };
        const key = JSON.stringify(state);
        const file = join(out, `${num(shot.first + k)}.jpg`);
        if (key === previous) copyFileSync(shown, file);
        else {
          await page.evaluate((s) => (window as unknown as { draw: (s: unknown) => Promise<void> }).draw(s), state);
          await page.screenshot({ path: file, type: 'jpeg', quality: 94 });
          [previous, shown] = [key, file];
        }
      }
    }
    if (errors.length) throw new Error(`compositor errors: ${errors.slice(0, 3).join('; ')}`);
  } finally {
    await browser.close();
  }
  writeFileSync(join(work, 'film.srt'), toSrt(captions));
  return { work, out, audio, total, events, shots };
}

function contactSheets(work: string, stills: string) {
  const files = readdirSync(stills).sort();
  const list = join(stills, 'list.txt');
  writeFileSync(list, files.map((f) => `file '${f}'\nduration 1`).join('\n'));
  for (const old of readdirSync(work).filter((f) => f.startsWith('sheet-'))) rmSync(join(work, old));
  ffmpeg(['-f', 'concat', '-safe', '0', '-i', rel(list), '-vf', 'scale=640:360,tile=3x5:padding=6:color=white', '-fps_mode', 'passthrough', '-q:v', '3', `${rel(work)}/sheet-%02d.jpg`]);
}

/** What was heard in the real time shots of the extra films. */
function clipSounds(run: string, shots: Shot[]) {
  return shots.flatMap((shot) => {
    const path = shot.clip && join(run, 'extra', shot.clip, 'sound.wav');
    if (!path || shot.speed !== 1 || !existsSync(path)) return [];
    const wav = readWav(path);
    const from = Math.round(shot.simFrom * wav.rate);
    const samples = wav.samples.subarray(from, from + Math.round((shot.frames / FPS) * wav.rate));
    return samples.some((v) => v) ? [{ at: shot.first / FPS, samples: resample(samples, wav.rate, RATE) }] : [];
  });
}

function soundtrack(run: string, work: string, shots: Shot[], audio: ReturnType<typeof schedule>['audio'], seconds: number) {
  const speech = audio.map(({ utterance, at }) => {
    const wav = readWav(join(run, 'derived', utterance.wav));
    const from = Math.round(utterance.wav_start_s * wav.rate);
    const to = Math.round(utterance.wav_end_s * wav.rate);
    return { at, samples: resample(wav.samples.subarray(from, to), wav.rate, RATE) };
  });
  speech.push(...clipSounds(run, shots));
  const raw = join(work, 'mix.wav');
  writeWav(raw, mix(seconds, speech, process.env['FILM_MUSIC'] !== '0'));
  // Two passes of loudnorm: measure, then correct linearly to -16 LUFS.
  const target = 'loudnorm=I=-16:TP=-1.5:LRA=11';
  const report = ffmpeg(['-i', rel(raw), '-af', `${target}:print_format=json`, '-f', 'null', '-']);
  const m = JSON.parse(report.slice(report.lastIndexOf('{'))) as Record<string, string>;
  const final = join(work, 'sound.wav');
  ffmpeg(['-i', rel(raw), '-af', `${target}:measured_I=${m['input_i']}:measured_TP=${m['input_tp']}:measured_LRA=${m['input_lra']}:measured_thresh=${m['input_thresh']}:offset=${m['target_offset']}:linear=true`, '-ar', String(RATE), rel(final)]);
  return final;
}

function encode(work: string, frames: string, sound: string, total: number, synthetic: boolean, poster: number) {
  const suffix = synthetic ? '-PLACEHOLDER' : '';
  const film = join(work, `voice-rover${suffix}.mp4`);
  const small = join(work, `voice-rover-small${suffix}.mp4`);
  const colour = ['-color_primaries', 'bt709', '-color_trc', 'bt709', '-colorspace', 'bt709'];
  const convert = 'scale=in_range=full:out_range=tv:in_color_matrix=bt601:out_color_matrix=bt709,format=yuv420p';
  ffmpeg(['-framerate', String(FPS), '-i', `${rel(frames)}/%05d.jpg`, '-i', rel(sound), '-vf', convert, ...colour,
    '-c:v', 'libx264', '-preset', 'medium', '-crf', '18', '-c:a', 'aac', '-b:a', '192k', '-shortest', '-movflags', '+faststart', rel(film)]);
  // 9.3 MB of 10, sound and container included.
  const video = Math.floor((9.3e6 * 8) / (total / FPS) - 96e3);
  const pass = ['-i', rel(film), '-vf', 'scale=1280:720:flags=lanczos', '-c:v', 'libx264', '-preset', 'slow', '-b:v', String(video), '-passlogfile', `${rel(work)}/pass`];
  ffmpeg([...pass, '-pass', '1', '-an', '-f', 'null', '-']);
  ffmpeg([...pass, '-pass', '2', '-c:a', 'aac', '-b:a', '96k', '-movflags', '+faststart', rel(small)]);
  copyFileSync(join(frames, `${num(poster)}.jpg`), join(work, `poster${suffix}.jpg`));
  for (const file of [film, small]) console.log(`${file}  ${(statSync(file).size / 1e6).toFixed(1)} MB`);
  if (statSync(small).size >= 10e6) throw new Error('the small cut is not under 10 MB');
}

const [command, runArg, ...rest] = process.argv.slice(2);
if (!command || !runArg) throw new Error('usage: node src/film.ts make|plan|stills <runDir>');
const run = resolve(runArg);
if (!run.startsWith(join(VIDEO, 'runs'))) throw new Error('run folders live under video/runs/ (ffmpeg sees only video/)');
const started = Date.now();
if (command === 'plan') plan(run, loadRun(run));
else if (command === 'stills') {
  const i = rest.indexOf('--every');
  const { work, out } = await compose(run, i < 0 ? 3 : Number(rest[i + 1]));
  contactSheets(work, out);
  console.log(`contact sheets in ${work}`);
} else if (command === 'make') {
  const { work, out, audio, total, events, shots } = await compose(run, null);
  const sound = soundtrack(run, work, shots, audio, total / FPS);
  const poster = shots[0]!.first + Math.round(2.5 * FPS);
  encode(work, out, sound, total, events.synthetic, poster);
} else throw new Error(`unknown command ${command}`);
console.log(`done in ${Math.round((Date.now() - started) / 1000)} s`);
