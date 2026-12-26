import { expect, test } from '@playwright/test';

const SCREENS = [
  { width: 360, height: 740 },
  { width: 768, height: 1024 },
  { width: 1024, height: 768 },
];

for (const size of SCREENS) {
  test.describe(`${size.width} px`, () => {
    test.use({ viewport: size, hasTouch: true, isMobile: true });

    test('the header fits, and its pages open one at a time', async ({ page }) => {
      await page.goto('/?mock=1');
      const pages = {
        History: 'Mission history',
        Stock: 'Inventory',
        Health: 'Diagnostics',
        Photos: 'Patrol photos',
        Replay: 'Replay',
        '3D map': '3D map',
        Drive: 'Manual driving',
      };
      for (const [button, name] of Object.entries(pages)) {
        const menu = page.getByRole('button', { name: 'Pages', exact: true });
        // A click fails if an open page covers the button.
        if (await menu.isVisible()) await menu.click();
        await page.getByRole('button', { name: button, exact: true }).click();
        await expect(page.getByRole('complementary', { name })).toBeVisible();
        await expect(page.getByRole('complementary')).toHaveCount(1);
      }
      expect(await page.evaluate(() => document.documentElement.scrollWidth)).toBe(size.width);
    });
  });
}
