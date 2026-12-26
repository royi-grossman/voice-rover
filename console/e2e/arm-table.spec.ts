import { expect, test } from '@playwright/test';
import { FakeRobot } from './robot';

const TABLE = {
  boxes: [{ item: 'red box', on_table: true, along: 0.2, inset: 0.07, turn: 0 }],
  width: 0.7,
  depth: 0.4,
  box_size: 0.09,
  along_max: 0.29,
  inset_min: 0.065,
  inset_max: 0.11,
  refused: '',
};

for (const [width, height] of [
  [1440, 900],
  [1024, 768],
  [390, 844],
] as const) {
  test(`${width} px: with an arm, every button above the map can be pressed`, async ({ page }) => {
    await page.setViewportSize({ width, height });
    const robot = new FakeRobot();
    await robot.attach(page);
    await page.goto('/');
    await expect(page.getByTestId('connection')).toHaveText('Connected');
    robot.send('/arm/state', { stowed: true, holding: '' });
    robot.send('/sim/boxes', TABLE);
    for (const name of [
      'What the arm is thinking',
      'Move the boxes',
      'Heat map',
      'Keep out',
      'Slow',
    ]) {
      // A trial click fails if something else lies on top.
      await page.getByRole('button', { name, exact: true }).click({ trial: true, timeout: 5000 });
    }
    // Both use the place of the map: one at a time.
    await page.getByRole('button', { name: 'Move the boxes' }).click();
    await expect(page.getByTestId('table')).toBeVisible();
    await page.getByRole('button', { name: 'What the arm is thinking' }).click();
    await expect(page.getByTestId('arm-doing')).toBeVisible();
    await expect(page.getByTestId('table')).toHaveCount(0);
    await page.getByRole('button', { name: 'Show the map' }).click();
    await expect(page.getByTestId('table')).toBeVisible();
  });
}
