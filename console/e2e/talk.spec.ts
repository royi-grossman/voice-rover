import { expect, test, type Page } from '@playwright/test';
import { FakeRobot } from './robot';
import { Touch } from './touch';

test.use({ viewport: { width: 390, height: 844 }, hasTouch: true, isMobile: true });

const talkButton = (page: Page) => page.locator('[data-talk]');
const heard = (page: Page) => page.getByTestId('log').locator('.entry-heard');

/** Holds the button until the mock has enough audio to answer. */
async function hold(page: Page): Promise<Touch> {
  const touch = await Touch.on(page);
  await touch.down(1, talkButton(page));
  await expect(talkButton(page)).toHaveText(/Listening/);
  await page.waitForTimeout(1500); // Busy machines deliver the sound late.
  return touch;
}

test('records while a finger holds the button', async ({ page }) => {
  await page.goto('/?mock=1');
  const touch = await hold(page);
  // A small slip is not a release.
  await touch.slide(1, 5, 10);
  await expect(talkButton(page)).toHaveText(/Listening/);
  await touch.up(1);
  await expect(talkButton(page)).toHaveText(/Hold to talk/);
  await expect(heard(page)).toHaveCount(2);
});

test('ends the recording when the finger slides off', async ({ page }) => {
  await page.goto('/?mock=1');
  const touch = await hold(page);
  await touch.slide(1, 0, -200);
  await expect(talkButton(page)).toHaveText(/Hold to talk/);
  await expect(heard(page)).toHaveCount(2);
  // Coming back without lifting the finger does not start another one.
  await touch.slide(1, 0, 200);
  await touch.up(1);
  await expect(talkButton(page)).toHaveText(/Hold to talk/);
});

for (const [reason, leave] of [
  ['loses focus', () => void window.dispatchEvent(new Event('blur'))],
  [
    'is hidden',
    () => {
      Object.defineProperty(document, 'visibilityState', { value: 'hidden' });
      document.dispatchEvent(new Event('visibilitychange'));
    },
  ],
] as const) {
  test(`ends the recording when the page ${reason}`, async ({ page }) => {
    await page.goto('/?mock=1');
    await hold(page);
    await page.evaluate(leave);
    await expect(talkButton(page)).toHaveText(/Hold to talk/);
    await expect(heard(page)).toHaveCount(2);
  });
}

test('a long press opens no menu and selects no text', async ({ page }) => {
  await page.goto('/?mock=1');
  await page.evaluate(() => {
    window.addEventListener('contextmenu', (event) => {
      document.body.dataset.menu = String(!event.defaultPrevented);
    });
  });
  const touch = await hold(page);
  await page.waitForTimeout(800);
  const selected = await page.evaluate(() => window.getSelection()?.toString());
  await touch.up(1);
  expect(selected).toBe('');
  // Headless browsers do not always raise the menu for a long press, so also ask for it.
  await talkButton(page).dispatchEvent('contextmenu', { bubbles: true, cancelable: true });
  await expect(page.locator('body')).toHaveAttribute('data-menu', 'false');
  await expect(talkButton(page)).toHaveCSS('user-select', 'none');
});

test('says what to do after a tap that was too short', async ({ page }) => {
  await page.goto('/?mock=1');
  const touch = await Touch.on(page);
  await touch.down(1, talkButton(page));
  await touch.up(1);
  await expect(page.getByText('Hold the button while you speak')).toBeVisible();
});

test('Stop works while the other thumb holds the talk button', async ({ page }) => {
  await page.goto('/?mock=1');
  await expect(page.getByTestId('mission-state')).toHaveText('Exploring');
  const touch = await hold(page);
  await touch.down(2, page.getByRole('button', { name: /^Stop/ }));
  await expect(page.getByTestId('mission-state')).toHaveText('Idle');
  await touch.up(2);
  await touch.up(1);
});

test('ends the recording when the connection is lost', async ({ page }) => {
  const robot = new FakeRobot();
  await robot.attach(page);
  await page.goto('/');
  await expect(page.getByTestId('mission-state')).toHaveText('Navigating');
  await hold(page);
  await robot.drop();
  await expect(talkButton(page)).toHaveText(/Hold to talk/);
  await expect(page.locator('.talk-error')).toContainText('may not have heard you');
});

test('does not claim a lost sentence when the microphone was still opening', async ({ page }) => {
  await page.addInitScript(() => {
    const open = navigator.mediaDevices.getUserMedia.bind(navigator.mediaDevices);
    navigator.mediaDevices.getUserMedia = async (constraints) => {
      await new Promise((resolve) => setTimeout(resolve, 3000));
      return open(constraints);
    };
  });
  const robot = new FakeRobot();
  await robot.attach(page);
  await page.goto('/');
  await expect(page.getByTestId('mission-state')).toHaveText('Navigating');
  const touch = await Touch.on(page);
  await touch.down(1, talkButton(page));
  await expect(talkButton(page)).toHaveText(/Opening microphone/);
  await robot.drop();
  const error = page.locator('.talk-error');
  await expect(error).toContainText('before recording started');
  await expect(talkButton(page)).toHaveText(/Hold to talk/, { timeout: 10_000 });
  await expect(error).not.toContainText('may not have heard you');
  await expect(page.locator('.talk-notice')).toHaveText('');
});

test('discards the recording when the robot goes silent', async ({ page }) => {
  const robot = new FakeRobot();
  await robot.attach(page);
  await page.goto('/');
  await expect(page.getByTestId('mission-state')).toHaveText('Navigating');
  await hold(page);
  // The socket stays open, so a final chunk would still reach the robot.
  robot.fallSilent();
  await expect(talkButton(page)).toHaveText(/Hold to talk/, { timeout: 10_000 });
  await expect(page.locator('.talk-error')).toContainText('may not have heard you');
  await page.waitForTimeout(500);
  const audio = robot.packets.filter((p) => p.op === 'publish' && p.topic === '/voice/audio_in');
  expect(audio.length).toBeGreaterThan(0);
  expect(audio.filter((p) => p.msg?.last)).toHaveLength(0);
});

test('ends the recording when a held Enter key moves to another control', async ({ page }) => {
  await page.goto('/?mock=1');
  await talkButton(page).focus();
  await page.keyboard.down('Enter');
  await expect(talkButton(page)).toHaveText(/Listening/);
  await page.keyboard.press('Tab');
  await expect(talkButton(page)).toHaveText(/Hold to talk/);
  await page.keyboard.up('Enter');
});
