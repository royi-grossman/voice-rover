// Frames of the real console, fed with the run's own messages through a stand-in WebSocket and a
// controlled browser clock, so every frame shows exactly the sim time it is meant to show.
import { createReadStream, existsSync, mkdirSync, readFileSync } from 'node:fs';
import { extname, join } from 'node:path';
import { createInterface } from 'node:readline';
import type { Browser, Page } from 'playwright';
import { FPS, simTime, type Rect, type Shot } from './timeline.ts';

/** Sim time 0 as shown by the console's clock. */
const EPOCH = Date.UTC(2000, 0, 1);
const MIME: Record<string, string> = {
  '.html': 'text/html', '.js': 'text/javascript', '.css': 'text/css',
  '.woff2': 'font/woff2', '.svg': 'image/svg+xml',
};
// Only the newest of these matters when catching up to the start of a shot.
const LATEST_ONLY = new Set(['/map', '/scan', '/plan', '/camera/image_raw/compressed']);

export interface Message {
  t: number;
  topic: string;
  packet: string;
}

export async function readFeed(path: string): Promise<Message[]> {
  const out: Message[] = [];
  for await (const line of createInterface({ input: createReadStream(path), crlfDelay: Infinity })) {
    if (!line) continue;
    const { t, topic, msg } = JSON.parse(line) as { t: number; topic: string; msg: unknown };
    out.push({ t, topic, packet: JSON.stringify({ op: 'publish', topic, msg }) });
  }
  return out;
}

/** The history before a shot, without messages that a later one replaces. */
export function catchUp(feed: Message[], until: number): Message[] {
  const past = feed.filter((m) => m.t <= until);
  const last = new Map<string, number>();
  past.forEach((m, i) => {
    if (LATEST_ONLY.has(m.topic)) last.set(m.topic, i);
  });
  const map = last.get('/map') ?? -1;
  return past.filter((m, i) => {
    if (m.topic === '/map_updates') return i > map;
    return !LATEST_ONLY.has(m.topic) || last.get(m.topic) === i;
  });
}

/** Runs inside the page. */
function install() {
  const w = window as unknown as {
    __socket: { onmessage?: (e: { data: string }) => void } | null;
    __pending: number;
    __deliver: (packets: string[]) => void;
  };
  w.__pending = 0;
  const decode = window.createImageBitmap.bind(window);
  window.createImageBitmap = ((...args: Parameters<typeof decode>) => {
    w.__pending++;
    return decode(...args).finally(() => w.__pending--);
  }) as typeof window.createImageBitmap;
  class Replay {
    readyState = 0;
    onopen: (() => void) | null = null;
    onclose: (() => void) | null = null;
    onmessage: ((e: { data: string }) => void) | null = null;
    constructor() {
      w.__socket = this;
      setTimeout(() => {
        this.readyState = 1;
        this.onopen?.();
      }, 0);
    }
    send() {}
    close() {}
  }
  window.WebSocket = Replay as unknown as typeof WebSocket;
  w.__deliver = (packets) => {
    for (const data of packets) w.__socket?.onmessage?.({ data });
  };
}

const deliver = (page: Page, packets: string[]) =>
  page.evaluate((p) => (window as unknown as { __deliver: (p: string[]) => void }).__deliver(p), packets);

export async function captureConsole(
  browser: Browser,
  dist: string,
  feed: Message[],
  shot: Shot,
  source: 'map' | 'console',
  rect: Rect,
  frames: number[],
  out: string,
): Promise<void> {
  if (!existsSync(join(dist, 'index.html'))) {
    throw new Error('console is not built: run `npm ci && npm run build` in console/');
  }
  mkdirSync(out, { recursive: true });
  const scale = source === 'map' ? 1.6 : 1.5;
  const context = await browser.newContext({
    viewport: { width: Math.round(rect.w / scale), height: Math.round(rect.h / scale) },
    deviceScaleFactor: scale,
    timezoneId: 'UTC',
    locale: 'en-GB',
    reducedMotion: 'reduce',
  });
  try {
    const page = await context.newPage();
    const errors: string[] = [];
    page.on('pageerror', (e) => errors.push(e.message));
    await page.route('http://console.local/**', (route) => {
      const path = new URL(route.request().url()).pathname;
      const file = join(dist, path === '/' ? 'index.html' : path);
      if (!existsSync(file)) return route.fulfill({ status: 404 });
      return route.fulfill({ body: readFileSync(file), contentType: MIME[extname(file)] ?? 'application/octet-stream' });
    });
    await page.clock.install({ time: EPOCH });
    await page.addInitScript(install);
    await page.goto('http://console.local/?capture=1&ws=ws://localhost:9090');
    await page.clock.pauseAt(EPOCH + 1000);
    await page.clock.runFor(200);
    if (source === 'map') {
      await page.addStyleTag({
        content:
          '.map-panel{position:fixed!important;inset:0;width:100vw!important;height:100vh!important;z-index:1000;border:0;border-radius:0}' +
          '.side,.map-panel .pose{display:none!important}',
      });
    }
    await page.evaluate(() => document.fonts.ready);

    let next = 0;
    const history = catchUp(feed, shot.simFrom);
    let batch: string[] = [];
    let at = 0;
    const flush = async () => {
      if (!batch.length) return;
      await page.clock.setSystemTime(EPOCH + at * 1000);
      await deliver(page, batch);
      batch = [];
    };
    for (const m of history) {
      // Log entries are stamped on arrival, so the clock follows them.
      if (m.topic.startsWith('/voice/') && m.t !== at) await flush();
      at = m.t;
      batch.push(m.packet);
      if (m.topic.startsWith('/voice/') || batch.length >= 1500) await flush();
    }
    await flush();
    while (next < feed.length && feed[next]!.t <= shot.simFrom) next++;

    const wanted = new Set(frames);
    const end = Math.max(...frames);
    const step = (shot.speed * 1000) / FPS;
    let elapsed = 0;
    for (let k = 0; k <= end; k++) {
      const sim = simTime(shot, k);
      const packets: string[] = [];
      while (next < feed.length && feed[next]!.t <= sim) packets.push(feed[next++]!.packet);
      await page.clock.setSystemTime(EPOCH + sim * 1000);
      if (packets.length) await deliver(page, packets);
      // runFor takes whole milliseconds.
      const target = Math.round((k + 1) * step);
      await page.clock.runFor(target - elapsed);
      elapsed = target;
      if (!wanted.has(k)) continue;
      // Polled from here: the page's own timers are frozen.
      while (await page.evaluate(() => (window as unknown as { __pending: number }).__pending > 0));
      await page.screenshot({ path: join(out, `${String(k).padStart(5, '0')}.jpg`), type: 'jpeg', quality: 93 });
    }
    if (errors.length) throw new Error(`console errors: ${errors.slice(0, 3).join('; ')}`);
  } finally {
    await context.close();
  }
}
