import { expect, test, type Page } from '@playwright/test';

/** Stands in for rosbridge: both cameras send plain colours, so a pixel tells which one is shown. */
async function serve(page: Page, chase: boolean): Promise<void> {
  await page.goto('about:blank');
  const [grey, red] = await page.evaluate(() =>
    ['#808080', '#c00000'].map((colour) => {
      const canvas = document.createElement('canvas');
      canvas.width = 960;
      canvas.height = 540;
      const context = canvas.getContext('2d')!;
      context.fillStyle = colour;
      context.fillRect(0, 0, 960, 540);
      return canvas.toDataURL('image/jpeg').split(',')[1]!;
    }),
  );
  await page.routeWebSocket(/:9090/, (socket) => {
    const send = (topic: string, data: string) => {
      const header = { stamp: { sec: 0, nanosec: 0 }, frame_id: '' };
      socket.send(JSON.stringify({ op: 'publish', topic, msg: { header, format: 'jpeg', data } }));
    };
    const timer = setInterval(() => {
      send('/camera/image_raw/compressed', grey!);
      if (chase) send('/film/chase_view/compressed', red!);
    }, 100);
    page.on('close', () => {
      clearInterval(timer);
    });
  });
}

const red = (page: Page) =>
  page.getByTestId('camera-canvas').evaluate((canvas: HTMLCanvasElement) => {
    const [r, g] = canvas.getContext('2d')!.getImageData(5, 5, 1, 1).data;
    return r! > 150 && g! < 50;
  });

test('switches between the robot camera and the chase view', async ({ page }) => {
  await serve(page, true);
  await page.goto('/');
  const robot = page.getByRole('button', { name: 'Robot camera' });
  const chase = page.getByRole('button', { name: 'Chase view' });
  await expect(robot).toHaveAttribute('aria-pressed', 'true');
  expect(await red(page)).toBe(false);

  await chase.click();
  await expect(chase).toHaveAttribute('aria-pressed', 'true');
  await expect.poll(() => red(page)).toBe(true);
  await expect(page.getByRole('img', { name: 'View from behind the robot' })).toBeVisible();

  await robot.click();
  await expect.poll(() => red(page)).toBe(false);
});

test('offers no chase view without its topic, nor in capture mode', async ({ page }) => {
  await serve(page, false);
  await page.goto('/');
  await expect(page.getByText('960×540')).toBeVisible();
  await expect(page.getByRole('button', { name: 'Chase view' })).toHaveCount(0);

  await serve(page, true);
  await page.goto('/?capture=1');
  await expect(page.getByText('960×540')).toBeVisible();
  await page.waitForTimeout(500);
  await expect(page.getByRole('button', { name: 'Chase view' })).toHaveCount(0);
  expect(await red(page)).toBe(false);
});

test.describe('phone', () => {
  test.use({ viewport: { width: 360, height: 740 }, hasTouch: true, isMobile: true });

  test('has room for the switch', async ({ page }) => {
    await serve(page, true);
    await page.goto('/');
    await page.getByRole('button', { name: 'Chase view' }).tap();
    const panel = (await page.locator('.camera-panel').boundingBox())!;
    const tag = (await page.locator('.camera-panel .tag').boundingBox())!;
    expect(tag.x + tag.width).toBeLessThan(panel.x + panel.width);
    expect(
      (await page.getByRole('button', { name: 'Chase view' }).boundingBox())!.height,
    ).toBeGreaterThanOrEqual(40);
  });
});
