/**
 * Renders the console against the mock at the three design widths.
 * Usage: npm run screenshots -- [output-dir]   (default: screenshots/, not committed)
 */
import { mkdirSync } from 'node:fs';
import { chromium } from '@playwright/test';
import { createServer } from 'vite';

const out = process.argv[2] ?? 'screenshots';
mkdirSync(out, { recursive: true });

const server = await createServer({ server: { port: 5199, strictPort: false } });
await server.listen();
const base = server.resolvedUrls!.local[0]!;
const browser = await chromium.launch();

const shots = [
  { name: 'console-mock-1920-capture', width: 1920, height: 1080, query: '?mock=1&capture=1' },
  { name: 'console-mock-1920', width: 1920, height: 1080, query: '?mock=1' },
  { name: 'console-mock-1280', width: 1280, height: 720, query: '?mock=1' },
  { name: 'console-mock-half', width: 960, height: 1080, query: '?mock=1' },
  { name: 'console-mock-phone', width: 390, height: 844, query: '?mock=1' },
];

for (const shot of shots) {
  const page = await browser.newPage({ viewport: { width: shot.width, height: shot.height } });
  page.on('console', (m) => {
    if (m.type() === 'error' || m.type() === 'warning') console.log(shot.name, m.text());
  });
  page.on('pageerror', (e) => {
    console.log(shot.name, e.message);
  });
  await page.goto(base + shot.query);
  await page.getByTestId('places').getByText('area A').waitFor();
  await page.keyboard.press('Shift');
  // Capture mode has no input to type into, so it shows the exploration as it is.
  if (!shot.query.includes('capture')) {
    await page.getByLabel('Type a command').fill('where are you');
    await page.getByRole('button', { name: 'Send' }).click();
    await page.getByLabel('Type a command').fill('go to area A');
    await page.getByRole('button', { name: 'Send' }).click();
    await page.locator('body').click({ position: { x: 5, y: 5 } });
  }
  await page.waitForTimeout(3500);
  await page.screenshot({ path: `${out}/${shot.name}.png`, fullPage: false });
  if (shot.width < 600) {
    await page.screenshot({ path: `${out}/${shot.name}-full.png`, fullPage: true });
  }
  console.log('wrote', `${out}/${shot.name}.png`);
  await page.close();
}

await browser.close();
await server.close();
