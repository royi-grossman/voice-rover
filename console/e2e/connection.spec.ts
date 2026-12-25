import { expect, test } from '@playwright/test';
import { FakeRobot } from './robot';

test('Stop warns when it could not be sent, until it has worked', async ({ page }) => {
  const robot = new FakeRobot();
  await robot.attach(page);
  await page.goto('/');
  const state = page.getByTestId('mission-state');
  const warning = page.locator('.stop-warning');
  const stop = page.getByRole('button', { name: /^Stop/ });
  await expect(state).toHaveText('Navigating');

  await robot.drop();
  await expect(page.getByTestId('connection')).toContainText('No connection, retrying');
  await expect(page.locator('.veil')).toBeVisible();
  await expect(state).toHaveText('Last known: Navigating');
  await expect(stop).toHaveAttribute('aria-disabled', 'true');
  await expect(stop).toContainText('No link');
  await expect(warning).toHaveCount(0);

  await page.keyboard.press('Escape');
  await expect(warning).toContainText('Stop was not sent');
  await page.getByRole('button', { name: 'Dismiss' }).click();
  await expect(warning).toHaveCount(0);
  await stop.click({ force: true });
  await expect(warning).toContainText('Stop was not sent');
  expect(robot.stops).toBe(0);

  // Nothing is sent late: the operator is asked to press it again.
  robot.reachable = true;
  await expect(page.getByTestId('connection')).toHaveText('Connected', { timeout: 10_000 });
  await expect(state).toHaveText('Navigating');
  await expect(warning).toContainText('press Stop again');
  expect(robot.stops).toBe(0);

  await stop.click();
  await expect(state).toHaveText('Idle');
  await expect(warning).toHaveCount(0);
  expect(robot.stops).toBe(1);
});

test('Stop warns when the robot does not react to it', async ({ page }) => {
  const robot = new FakeRobot();
  robot.obeys = false;
  await robot.attach(page);
  await page.goto('/');
  await expect(page.getByTestId('mission-state')).toHaveText('Navigating');

  await page.getByRole('button', { name: /^Stop/ }).focus();
  await page.keyboard.press('Enter');
  await expect(page.locator('.stop-warning')).toContainText('has not confirmed the stop');
  robot.obeys = true;
  await page.keyboard.press('Escape');
  await expect(page.locator('.stop-warning')).toHaveCount(0);
  await expect(page.getByTestId('mission-state')).toHaveText('Idle');
  expect(robot.stops).toBe(2);
});

test('shows a robot that has gone silent on an open connection', async ({ page }) => {
  const robot = new FakeRobot();
  await robot.attach(page);
  await page.goto('/');
  await expect(page.getByTestId('mission-state')).toHaveText('Navigating');

  robot.fallSilent();
  await expect(page.getByTestId('connection')).toHaveText('No data from the robot', {
    timeout: 10_000,
  });
  await expect(page.locator('.veil')).toContainText('No data from the robot');
  await expect(page.getByTestId('mission-state')).toHaveText('Last known: Navigating');

  robot.talk();
  await expect(page.getByTestId('connection')).toHaveText('Connected');
  await expect(page.locator('.veil')).toHaveCount(0);
  expect(robot.connections).toBe(1);
});
