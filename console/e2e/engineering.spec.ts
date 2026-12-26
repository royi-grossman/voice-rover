import AxeBuilder from '@axe-core/playwright';
import { expect, test } from '@playwright/test';
import { FakeRobot } from './robot';

const VIEW = {
  header: { stamp: { sec: 45, nanosec: 0 }, frame_id: 'odom' },
  points: 2,
  candidates: [0, 0, 1, 0.2, 0, 0, 1, -0.2],
  chosen: [0, 0, 1, 0],
  wanted_speed: 0.55,
  wanted_turn: 0,
  sent_speed: 0.2,
  sent_turn: 0,
  streams: ['lidar', 'path'],
  rates: [10, 0],
  ages: [0.05, -1],
  real_time_factor: 0.8,
  projection: [400, -280, 0, 0, 250, 0, -280, 0, 1, 0, 0, 0],
};

test('shows what the robot considers, and asks for it only meanwhile', async ({ page }) => {
  const robot = new FakeRobot();
  await robot.attach(page);
  await page.goto('/');
  await expect(page.getByText('Connected')).toBeVisible();
  const ops = (topic: string) =>
    robot.packets.filter((packet) => packet.topic === topic).map(({ op }) => op);
  expect(ops('/engineering/view')).toEqual([]);

  await page.getByRole('button', { name: 'Engineering' }).click();
  await expect.poll(() => ops('/engineering/view')).toEqual(['subscribe']);
  robot.send('/engineering/view', VIEW);
  await expect(page.getByTestId('eng-considered')).toHaveText('800, 2 shown');
  await expect(page.getByTestId('eng-inputs')).toContainText('lidar10.0 Hz0.05 s');
  await expect(page.getByTestId('eng-inputs')).toContainText('pathidle');
  await expect(page.getByTestId('eng-sent')).toHaveText('0.20 m/s');
  await expect(page.getByTestId('eng-state')).toContainText('Navigating');
  await expect(page.getByRole('button', { name: /^Stop/ })).toBeVisible();
  const { violations } = await new AxeBuilder({ page }).analyze();
  expect(violations).toEqual([]);

  await page.getByRole('button', { name: 'Back to the map' }).click();
  await expect(page.getByTestId('map-canvas')).toBeVisible();
  for (const topic of ['/engineering/view', '/local_costmap/costmap', '/detections']) {
    await expect.poll(() => ops(topic)).toEqual(['subscribe', 'unsubscribe']);
  }
});
