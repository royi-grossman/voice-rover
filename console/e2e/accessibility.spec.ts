import { AxeBuilder } from '@axe-core/playwright';
import { expect, test, type Page } from '@playwright/test';
import { FakeRobot } from './robot';

async function expectNoViolations(page: Page) {
  const { violations } = await new AxeBuilder({ page }).analyze();
  expect(violations.map((v) => `${v.id}: ${v.nodes.map((n) => n.html).join(' ')}`)).toEqual([]);
}

for (const { name, ...use } of [
  { name: 'phone', viewport: { width: 360, height: 740 }, hasTouch: true, isMobile: true },
  { name: 'tablet', viewport: { width: 768, height: 1024 }, hasTouch: true, isMobile: true },
  { name: 'desktop', viewport: { width: 1280, height: 720 } },
]) {
  test.describe(name, () => {
    test.use(use);

    test('axe finds nothing while the robot drives and listens', async ({ page }) => {
      await page.goto('/?mock=1');
      await page.getByRole('button', { name: 'area A', exact: true }).click();
      await expect(page.getByTestId('mission-state')).toHaveText('Navigating');
      await expectNoViolations(page);
      await page.getByRole('button', { name: 'Connection settings' }).click();
      await expectNoViolations(page);
      await page.getByRole('button', { name: 'Cancel' }).click();
      await page.locator('[data-talk]').focus();
      await page.keyboard.down('Enter');
      await expect(page.getByText('Listening')).toBeVisible();
      await expectNoViolations(page);
      await page.keyboard.up('Enter');
    });

    test('axe finds nothing after the connection is lost', async ({ page }) => {
      const robot = new FakeRobot();
      await robot.attach(page);
      await page.goto('/');
      await expect(page.getByTestId('mission-state')).toHaveText('Navigating');
      await robot.drop();
      await page.keyboard.press('Escape');
      await expect(page.locator('.stop-warning')).toBeVisible();
      await expectNoViolations(page);
    });
  });
}

test('every control can be reached and used with the keyboard', async ({ page }) => {
  await page.goto('/?mock=1');
  await expect(page.getByTestId('places')).toContainText('area A');
  await page.getByLabel('Type a command').fill('where are you');
  await page.locator('body').click({ position: { x: 4, y: 4 } });

  const controls = page.locator('button:enabled, input, [tabindex="0"]');
  const total = await controls.count();
  const reached = new Set<string>();
  for (let i = 0; i < total; i++) {
    await page.keyboard.press('Tab');
    const focused = page.locator(':focus');
    await expect(focused).toHaveCSS('outline-style', 'solid');
    await expect(focused).toHaveCSS('outline-width', '2px');
    reached.add(await focused.evaluate((el) => el.outerHTML));
  }
  expect(reached.size).toBe(total);

  await page.getByRole('button', { name: 'Follow the robot' }).focus();
  await page.keyboard.press('Space');
  await expect(page.getByRole('button', { name: 'Follow the robot' })).toHaveAttribute(
    'aria-pressed',
    'true',
  );
  await page.getByRole('button', { name: 'area B', exact: true }).focus();
  await page.keyboard.press('Enter');
  await expect(page.getByTestId('mission-place')).toHaveText('area B');
  await page.getByRole('button', { name: /^Stop/ }).focus();
  await page.keyboard.press('Enter');
  await expect(page.getByTestId('mission-state')).toHaveText('Idle');
});

test('closing the settings returns the focus and does not stop the robot', async ({ page }) => {
  await page.goto('/?mock=1');
  const settings = page.getByRole('button', { name: 'Connection settings' });
  await settings.focus();
  await page.keyboard.press('Enter');
  await expect(page.getByLabel('rosbridge address')).toBeFocused();
  await page.keyboard.press('Escape');
  await expect(settings).toBeFocused();
  await expect(page.getByTestId('mission-state')).toHaveText('Exploring');
});

test('announces every robot answer once, and nothing else from the log', async ({ page }) => {
  await page.goto('/?mock=1');
  const announced = page.getByRole('status').filter({ has: page.locator('span') });
  await expect(announced.filter({ hasText: 'I found' })).toHaveCount(1);
  await expect(page.getByRole('log')).toHaveAttribute('aria-live', 'off');

  // The same answer twice has to change the page twice, or the second one stays unspoken.
  await page.getByTestId('reply').evaluate((region) => {
    const added: string[] = [];
    new MutationObserver((changes) => {
      for (const change of changes)
        for (const node of change.addedNodes) added.push(node.textContent ?? '');
      region.dataset.added = added.join('|');
    }).observe(region, { childList: true });
  });
  await page.keyboard.press('Escape');
  await expect(page.getByTestId('reply')).toHaveText('Stopping.');
  await page.keyboard.press('Escape');
  await expect(page.getByTestId('reply')).toHaveAttribute('data-added', 'Stopping.|Stopping.');
});

test('keeps still for people who asked for reduced motion', async ({ page }) => {
  await page.routeWebSocket(/:9090/, (socket) => socket.close());
  await page.goto('/');
  const dot = page.locator('.link-down .dot');
  await expect(dot).toHaveCSS('animation-name', 'blink');
  await page.emulateMedia({ reducedMotion: 'reduce' });
  await expect(dot).toHaveCSS('animation-name', 'none');
  await expect(page.locator('.progress span')).toHaveCSS('transition-property', 'none');
});
