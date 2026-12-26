import { expect, test } from '@playwright/test';
import { sayings } from './tape';

test('a recording plays, pauses and jumps, and Stop stays the live one', async ({ page }) => {
  const file = await sayings([
    [0, 'Going to area A.'],
    [100, 'I have arrived at area A.'],
  ]);
  await page.goto('/?mock=1');
  await page.getByRole('button', { name: 'Replay', exact: true }).click();
  const replay = page.getByRole('complementary', { name: 'Replay' });
  await replay.getByLabel('Open recording').setInputFiles({
    name: 'run.mcap',
    mimeType: 'application/octet-stream',
    buffer: Buffer.from(file),
  });
  await expect(replay.getByText('Going to area A.')).toBeVisible();
  await expect(replay.getByText('I have arrived at area A.')).toBeHidden();
  await replay.getByRole('button', { name: 'Pause' }).click();
  const timeline = replay.getByRole('slider', { name: 'Timeline' });
  await timeline.fill('100000');
  await expect(replay.getByText('I have arrived at area A.')).toBeVisible();
  await expect(replay.getByTestId('replay-time')).toHaveText('1:40 / 1:40');
  await timeline.fill('1000');
  await expect(replay.getByText('I have arrived at area A.')).toBeHidden();
  await expect(page.getByRole('button', { name: /stop/i }).first()).toBeInViewport();

  await replay.getByLabel('Open recording').setInputFiles({
    name: 'other.mcap',
    mimeType: 'application/octet-stream',
    buffer: Buffer.from('nothing'),
  });
  await expect(replay.getByRole('status')).toContainText('Cannot read other.mcap');
});
