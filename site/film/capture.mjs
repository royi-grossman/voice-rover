// Films the two views at the top of the page, frame by frame, for the README.
//
//   node site/film/capture.mjs out/film/frames [frames per second] [width]
//
// Needs Playwright with Chromium.

import { mkdirSync } from 'node:fs';
import { createRequire } from 'node:module';
import { join } from 'node:path';
import { address, server } from './serve.mjs';

const { chromium } = createRequire(import.meta.url)('playwright');
const [out = 'out/film/frames', fps = '12', width = '960'] = process.argv.slice(2);

mkdirSync(out, { recursive: true });
const browser = await chromium.launch();
const page = await browser.newPage({
  viewport: { width: Number(width) + 40, height: 900 },
  reducedMotion: 'reduce',
});
await page.goto(address);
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
