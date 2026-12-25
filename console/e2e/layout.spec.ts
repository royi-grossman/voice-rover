import { expect, test, type Page } from '@playwright/test';
import { Touch } from './touch';

const box = async (page: Page, selector: string) =>
  (await page.locator(selector).first().boundingBox())!;

const phones = [
  { width: 360, height: 740 },
  { width: 390, height: 844 },
  { width: 740, height: 360 },
];

for (const viewport of phones) {
  test.describe(`phone ${viewport.width}x${viewport.height}`, () => {
    test.use({ viewport, hasTouch: true, isMobile: true });

    test('keeps Stop and talk in reach without covering anything', async ({ page }) => {
      await page.goto('/?mock=1');
      await expect(page.getByTestId('places')).toContainText('area A');

      for (const panel of ['.map-panel', '.camera-panel', '.log-panel']) {
        await page.locator(panel).scrollIntoViewIfNeeded();
        await expect(page.locator(panel)).toBeInViewport();
        for (const control of ['.stop', '.talk']) {
          await expect(page.locator(control)).toBeInViewport({ ratio: 1 });
          // Under the thumb: in the bottom part of the screen, and large.
          const { y, width, height } = await box(page, control);
          expect(y).toBeGreaterThan(viewport.height / 2);
          expect(Math.min(width, height)).toBeGreaterThanOrEqual(48);
        }
        expect(await page.evaluate(() => document.documentElement.scrollWidth)).toBe(
          viewport.width,
        );
      }

      const stop = await box(page, '.stop');
      for (const other of ['.talk', '.talk-row .icon-button', '#command', '.text-form .button']) {
        const { x, width } = await box(page, other);
        expect(x + width, other).toBeLessThanOrEqual(stop.x);
      }
    });

    test('can be scrolled past the map', async ({ page }) => {
      await page.goto('/?mock=1');
      const [header, map, dock] = await Promise.all(
        ['.header', '.map-panel', '.talk-panel'].map((selector) => box(page, selector)),
      );
      const free = dock!.y - (header!.y + header!.height);
      if (viewport.height > viewport.width) expect(free - map!.height).toBeGreaterThan(100);
      else {
        // On its side the map fills the screen, so a swipe over it scrolls the page.
        expect(free).toBeGreaterThan(160);
        const touch = await Touch.on(page);
        await touch.down(1, page.getByTestId('map-canvas'));
        for (let i = 0; i < 8; i++) await touch.slide(1, 0, -15);
        await touch.up(1);
        await expect.poll(() => page.evaluate(() => window.scrollY)).toBeGreaterThan(50);
      }
    });
  });
}

test.describe('phone', () => {
  test.use({ viewport: { width: 390, height: 844 }, hasTouch: true, isMobile: true });

  test('shows the latest robot answer next to the talk button', async ({ page }) => {
    await page.goto('/?mock=1');
    await page.getByRole('button', { name: 'area A', exact: true }).tap();
    await expect(page.getByTestId('reply')).toHaveText('Going to area A.');
    await expect(page.getByTestId('reply')).toBeInViewport({ ratio: 1 });
  });
});

for (const viewport of [{ width: 320, height: 640 }, ...phones, { width: 820, height: 1180 }]) {
  test.describe(`map buttons on ${viewport.width}x${viewport.height}`, () => {
    test.use({ viewport, hasTouch: true, isMobile: true });

    test('do not cover each other', async ({ page }) => {
      await page.goto('/?mock=1');
      await page.getByRole('button', { name: 'Heat map' }).tap();
      await page.getByRole('button', { name: 'Keep out' }).tap();
      const map = await box(page, '.map-panel');
      const shown = [];
      for (const selector of ['.top-left', '.view-controls', '.zone-controls', '.legend']) {
        if (!(await page.locator(selector).isVisible())) continue;
        const { x, y, width, height } = await box(page, selector);
        expect(x, selector).toBeGreaterThanOrEqual(map.x);
        expect(x + width, selector).toBeLessThanOrEqual(map.x + map.width);
        expect(y + height, selector).toBeLessThanOrEqual(map.y + map.height);
        for (const other of shown) {
          const apart =
            x >= other.x + other.width ||
            other.x >= x + width ||
            y >= other.y + other.height ||
            other.y >= y + height;
          expect(apart, `${selector} and ${other.selector}`).toBe(true);
        }
        shown.push({ selector, x, y, width, height });
      }
      for (const name of ['Heat map', 'Keep out', 'Slow', 'Clear zones']) {
        const { height } = (await page.getByRole('button', { name }).boundingBox())!;
        expect(height, name).toBeGreaterThanOrEqual(40);
      }
    });
  });
}

test.describe('1920x1080, as filmed', () => {
  test.use({ viewport: { width: 1920, height: 1080 } });

  test('keeps its layout', async ({ page }) => {
    await page.goto('/?mock=1&capture=1');
    await expect(page.getByTestId('places')).toContainText('area A');
    const expected = {
      '.header': [0, 0, 1920, 64],
      '.map-panel': [12, 76, 1289, 879],
      '.mission-panel': [12, 967, 1289, 101],
      '.camera-panel': [1313, 76, 595, 484],
      '.log-panel': [1313, 572, 595, 414],
      '.talk-panel': [1313, 998, 595, 70],
    };
    for (const [selector, rect] of Object.entries(expected)) {
      const { x, y, width, height } = await box(page, selector);
      [x, y, width, height].forEach((value, i) => {
        expect(Math.abs(value - rect[i]!), `${selector} ${i}`).toBeLessThanOrEqual(1);
      });
    }
  });
});
