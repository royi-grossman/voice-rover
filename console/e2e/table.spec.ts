import AxeBuilder from '@axe-core/playwright';
import { expect, test } from '@playwright/test';
import { FakeRobot } from './robot';

const spot = (item: string, along: number) => ({
  item,
  on_table: true,
  along,
  inset: 0.07,
  turn: 0,
});
const TABLE = {
  boxes: [spot('blue box', 0), spot('green box', -0.2), spot('red box', 0.2)],
  width: 0.7,
  depth: 0.4,
  box_size: 0.09,
  along_max: 0.29,
  inset_min: 0.065,
  inset_max: 0.11,
  refused: '',
};

test('puts a box where it is dragged to, and tells only the simulator', async ({ page }) => {
  const robot = new FakeRobot();
  await robot.attach(page);
  await page.goto('/');
  await expect(page.getByText('Connected')).toBeVisible();
  const open = page.getByRole('button', { name: 'Move the boxes' });
  await expect(open).toHaveCount(0);
  robot.send('/sim/boxes', TABLE);
  await open.click();

  const wishes = () =>
    robot.packets
      .filter(({ op, topic }) => op === 'publish' && topic === '/sim/place_box')
      .map(({ msg }) => msg as unknown as (typeof TABLE)['boxes'][number]);
  const red = page.getByRole('button', { name: /^red box/ });
  const from = (await red.boundingBox())!;
  const top = (await page.getByTestId('table').boundingBox())!;
  const metre = top.width / 0.74;
  await page.mouse.move(from.x + from.width / 2, from.y + from.height / 2);
  await page.mouse.down();
  await page.mouse.move(from.x + from.width / 2 + 0.05 * metre, from.y + from.height / 2, {
    steps: 4,
  });
  await page.mouse.up();
  await expect.poll(() => wishes().length).toBe(1);
  expect(wishes()[0]!.item).toBe('red box');
  expect(wishes()[0]!.along).toBeCloseTo(0.25, 1);

  await red.press('ArrowLeft');
  await expect.poll(() => wishes().length).toBe(2);
  expect(wishes()[1]!.along).toBeCloseTo(0.18);
  await page.getByRole('button', { name: 'Turn the red box' }).click();
  await expect.poll(() => wishes()[2]?.turn).toBeCloseTo(Math.PI / 12);

  robot.send('/sim/boxes', {
    ...TABLE,
    boxes: TABLE.boxes.map((b) => (b.item === 'red box' ? { ...b, on_table: false } : b)),
    refused: 'The robot has the red box.',
  });
  await expect(page.getByRole('status').getByText('The robot has the red box.')).toBeVisible();
  await expect(page.getByRole('button', { name: 'Fetch the red box' })).toBeVisible();
  const { violations } = await new AxeBuilder({ page }).analyze();
  expect(violations).toEqual([]);
  const told = robot.packets.filter(({ op }) => op === 'publish').map(({ topic }) => topic);
  expect([...new Set(told)]).toEqual(['/sim/place_box']);
});
