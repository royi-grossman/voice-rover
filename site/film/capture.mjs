// Films the two views at the top of the page, frame by frame, for the README.
//
//   node site/film/capture.mjs out/film/frames [frames per second] [width]
//
// Needs Playwright with Chromium. Then, for example:
//   ffmpeg -framerate 12 -i out/film/frames/%05d.png -c:v libwebp_anim -q:v 60 -loop 0 hero.webp

import { mkdirSync } from 'node:fs';
import { createServer } from 'node:http';
import { createRequire } from 'node:module';
import { readFile } from 'node:fs/promises';
import { extname, join, normalize } from 'node:path';
import { fileURLToPath } from 'node:url';

const { chromium } = createRequire(import.meta.url)('playwright');
const site = fileURLToPath(new URL('..', import.meta.url));
const [out = 'out/film/frames', fps = '12', width = '960'] = process.argv.slice(2);
const TYPES = {
  '.html': 'text/html', '.css': 'text/css', '.js': 'text/javascript', '.svg': 'image/svg+xml',
  '.mp4': 'video/mp4', '.jpg': 'image/jpeg', '.png': 'image/png', '.woff2': 'font/woff2',
};

// Seeking in a film needs a server that answers requests for a part of the file.
const server = createServer(async (request, response) => {
  const path = normalize(new URL(request.url, 'http://x').pathname).replace(/\/$/, '/index.html');
  try {
    const data = await readFile(join(site, path));
    const range = /bytes=(\d+)-(\d*)/.exec(request.headers.range ?? '');
    const from = range ? Number(range[1]) : 0;
    const to = range?.[2] ? Number(range[2]) : data.length - 1;
    response.writeHead(range ? 206 : 200, {
      'content-type': TYPES[extname(path)] ?? 'application/octet-stream',
      'accept-ranges': 'bytes',
      ...(range && { 'content-range': `bytes ${from}-${to}/${data.length}` }),
    });
    response.end(data.subarray(from, to + 1));
  } catch {
    response.writeHead(404).end();
  }
}).listen(0);

mkdirSync(out, { recursive: true });
const browser = await chromium.launch();
const page = await browser.newPage({
  viewport: { width: Number(width) + 40, height: 900 },
  reducedMotion: 'reduce',
});
await page.goto(`http://localhost:${server.address().port}/`);
await page.addStyleTag({
  content: '.controls { display: none !important } .stage { border-radius: 0 !important }',
});
const stage = page.locator('#stage');
const seconds = await page.evaluate(async () => {
  const film = document.getElementById('film');
  if (film.readyState < 2) await new Promise((done) => (film.onloadeddata = done));
  await document.fonts.ready;
  return film.duration;
});
const count = Math.floor(seconds * fps);
for (let n = 0; n < count; n += 1) {
  await page.evaluate(async (t) => {
    const film = document.getElementById('film');
    if (Math.abs(film.currentTime - t) > 1e-3) {
      const ready = new Promise((done) => (film.onseeked = done));
      film.currentTime = t;
      await ready;
    }
    window.showAt(t * window.RUN.speed);
    await new Promise((done) => requestAnimationFrame(() => requestAnimationFrame(done)));
  }, n / fps);
  await stage.screenshot({ path: join(out, `${String(n).padStart(5, '0')}.png`) });
}
console.log(`${count} frames in ${out}`);
await browser.close();
server.close();
