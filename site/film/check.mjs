// Opens the page at three widths, light and dark. Fails on script errors, missing files, requests to
// other hosts, sideways scrolling, or a map that stays empty.
//
//   node site/film/check.mjs [folder for screenshots]

import { createRequire } from 'node:module';
import { join } from 'node:path';
import { address, server } from './serve.mjs';

const { chromium } = createRequire(import.meta.url)('playwright');
const out = process.argv[2];
const browser = await chromium.launch();
const problems = [];

for (const [width, height, colorScheme] of [[1440, 1000, 'light'], [820, 1100, 'dark'], [390, 844, 'light']]) {
  const page = await browser.newPage({
    viewport: { width, height },
    colorScheme,
    reducedMotion: 'reduce',
  });
  const problem = (text) => problems.push(`${width} px: ${text}`);
  page.on('pageerror', (error) => problem(error.message));
  page.on('request', (r) => r.url().startsWith(address) || problem(`asks ${r.url()}`));
  page.on('response', (r) => r.status() >= 400 && problem(`${r.status()} ${r.url()}`));
  await page.goto(address, { waitUntil: 'load' });
  await page.waitForFunction(() => window.showAt && document.fonts.status === 'loaded');
  await page.getByRole('button', { name: 'finds C', exact: true }).click({ force: true });
  await page.waitForFunction(
    () => Math.abs(document.getElementById('seek').value - window.RUN.marks.at(-1)[0]) < 1,
  );

  const seen = await page.evaluate(() => {
    const canvas = document.getElementById('known');
    const { data } = canvas.getContext('2d').getImageData(0, 0, canvas.width, canvas.height);
    let floor = 0;
    for (let i = 0; i < data.length; i += 4) floor += data[i] > 200 && data[i + 1] > 200;
    return {
      floor: floor / (data.length / 4),
      sideways: document.documentElement.scrollWidth - window.innerWidth,
      steps: document.querySelectorAll('#steps tbody tr').length,
    };
  });
  if (seen.floor < 0.3) problem(`only ${Math.round(seen.floor * 100)} % of the map is known floor`);
  if (seen.sideways > 0) problem(`${seen.sideways} px too wide`);
  if (seen.steps !== 6) problem(`${seen.steps} steps in the table`);
  if (out) await page.screenshot({ path: join(out, `${width}.png`), fullPage: true });
  await page.close();
}
await browser.close();
server.close();
console.log(problems.length ? problems.join('\n') : 'page is fine at three widths');
process.exit(problems.length ? 1 : 0);
