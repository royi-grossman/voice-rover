import { expect, test } from '@playwright/test';

test('on a phone the header pages open one at a time and leave their buttons free', async ({
  page,
}) => {
  await page.setViewportSize({ width: 360, height: 740 });
  await page.goto('/?mock=1');
  const pages = { History: 'Mission history', Stock: 'Inventory', Health: 'Diagnostics' };
  for (const [button, name] of Object.entries(pages)) {
    // A click fails if an open page covers the button.
    await page.getByRole('button', { name: button, exact: true }).click();
    await expect(page.getByRole('complementary', { name })).toBeVisible();
    await expect(page.getByRole('complementary')).toHaveCount(1);
  }
});
