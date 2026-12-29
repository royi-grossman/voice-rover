import AxeBuilder from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import { FakeRobot } from './robot';

const point = (x: number, z: number) => ({ x, y: 0, z });

/** One message as recorded from the simulated robot while it reaches for the red box, shortened. */
const REACHING = {
  header: { stamp: { sec: 45, nanosec: 0 }, frame_id: 'base_footprint' },
  stage: 'gripping',
  item: 'red box',
  joints: [point(-0.035, 0.42), point(0.02, 0.8), point(0.35, 0.65), point(0.35, 0.51)],
  path: [point(0.17, 0.4), point(0.35, 0.51), point(0.54, 0.62)],
  target: [point(0.54, 0.47)],
  vacuum: 4.0,
  vacuum_held: 20,
  box_width: 0.09,
  box_height: 0.12,
  box_names: ['red box'],
  boxes: [{ position: point(0.54, 0.47), orientation: { x: 0, y: 0, z: 0, w: 1 } }],
  projection: [
    398.72, -280.04, -31.97, -97.91, 226.82, 0, -299.12, 1.89, 0.9968, 0, -0.0799, -0.2448,
  ],
  tag_ids: [5],
  tag_names: ['table'],
};

const ops = (robot: FakeRobot, topic: string) =>
  robot.packets.filter((packet) => packet.topic === topic).map(({ op }) => op);

async function open(page: Page, query = ''): Promise<FakeRobot> {
  const robot = new FakeRobot();
  await robot.attach(page);
  await page.goto(`/${query}`);
  await expect(page.getByText('Connected')).toBeVisible();
  return robot;
}

test('offers nothing for a robot without an arm', async ({ page }) => {
  await open(page, '?arm=1');
  await expect(page.getByTestId('mission-place')).toHaveText('area C');
  await expect(page.getByTestId('map-canvas')).toBeVisible();
  await expect(page.getByRole('button', { name: 'What the arm is thinking' })).toHaveCount(0);
});

test('shows what the arm is thinking, and asks for it only meanwhile', async ({ page }) => {
  const robot = await open(page);
  robot.send('/arm/state', { stowed: false, holding: '' });
  const show = page.getByRole('button', { name: 'What the arm is thinking' });
  await expect(show).toBeVisible();
  expect(ops(robot, '/arm/view')).toEqual([]);
  expect(ops(robot, '/detections')).toEqual([]);

  await show.click();
  await expect.poll(() => ops(robot, '/arm/view')).toEqual(['subscribe']);
  robot.send('/arm/view', REACHING);
  await expect(page.getByTestId('arm-doing')).toHaveText('Reaching for the red box');
  await expect(page.getByTestId('arm-vacuum')).toHaveText('4 kPa');

  robot.send('/arm/state', { stowed: false, holding: 'red box' });
  robot.send('/arm/view', { ...REACHING, vacuum: 39.8, target: [] });
  await expect(page.getByTestId('arm-doing')).toHaveText('Lifting the red box');
  await expect(page.getByTestId('arm-vacuum')).toHaveText('40 kPa');
  const { violations } = await new AxeBuilder({ page }).analyze();
  expect(violations).toEqual([]);

  await page.getByRole('button', { name: 'Show the map' }).click();
  await expect(page.getByTestId('map-canvas')).toBeVisible();
  await expect.poll(() => ops(robot, '/arm/view')).toEqual(['subscribe', 'unsubscribe']);
  expect(ops(robot, '/detections')).toEqual(['subscribe', 'unsubscribe']);
});
