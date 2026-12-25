import { expect, test } from '@playwright/test';

test('operates the simulated robot', async ({ page }) => {
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  page.on('console', (m) => {
    if (m.type() === 'error') errors.push(m.text());
  });

  await page.goto('/?mock=1');
  await expect(page.getByTestId('mock-badge')).toBeVisible();
  await expect(page.getByTestId('map-stats')).toContainText('m² mapped');
  await expect(page.getByTestId('places')).toContainText('area A');
  await expect(page.getByText('640×480')).toBeVisible();

  await expect(page.getByTestId('battery')).toContainText(/\d+%On battery/);

  const input = page.getByLabel('Type a command');
  await input.fill('go to area A');
  await input.press('Enter');
  const log = page.getByTestId('log');
  await expect(log).toContainText('go to area A');
  await expect(log).toContainText('Going to area A.');
  await expect(page.getByTestId('mission-state')).toHaveText('Navigating');
  await expect(page.getByTestId('mission-place')).toHaveText('area A');
  await expect(page.getByTestId('distance')).toContainText(/\d+\.\dm/);

  await page.getByRole('button', { name: /^Stop/ }).click();
  await expect(page.getByTestId('mission-state')).toHaveText('Idle');
  await expect(log).toContainText('Stopping.');

  await input.fill('charge yourself');
  await input.press('Enter');
  await expect(page.getByTestId('mission-state')).toHaveText('Docking');
  await expect(page.getByTestId('mission-place')).toHaveText('charging station');
  await page.getByRole('button', { name: /^Stop/ }).click();
  await expect(page.getByTestId('mission-state')).toHaveText('Idle');

  await input.fill('go to area A, then home');
  await input.press('Enter');
  await expect(page.getByTestId('mission-stops')).toHaveText('Then home');
  await page.getByRole('button', { name: /^Stop/ }).click();
  await expect(page.getByTestId('mission-stops')).toHaveCount(0);

  // Push to talk with the space bar, then the button.
  await page.locator('body').click({ position: { x: 4, y: 4 } });
  await page.keyboard.down('Space');
  await expect(page.getByText('Listening')).toBeVisible();
  await page.waitForTimeout(700);
  await page.keyboard.up('Space');
  await expect(page.getByText('Hold to talk')).toBeVisible();
  await expect(log.locator('.entry-heard')).toHaveCount(4);

  expect(errors).toEqual([]);
});

test('shows whom the robot follows', async ({ page }) => {
  const send: ((topic: string, msg: object) => void)[] = [];
  await page.routeWebSocket('ws://localhost:9090', (socket) => {
    send.push((topic, msg) => {
      socket.send(JSON.stringify({ op: 'publish', topic, msg }));
    });
  });
  await page.goto('/');
  await expect(page.getByTestId('connection')).toHaveText('Connected');
  const status = { place: '', distance_remaining: 1.4, detail: 'following the person' };
  send[0]!('/mission/status', { ...status, state: 9, person: 7 });
  await expect(page.getByTestId('mission-state')).toHaveText('Following');
  await expect(page.getByTestId('mission-place')).toHaveText('A person');
  await expect(page.getByTestId('distance')).toContainText('1.4');
  await expect(page.getByText('to the person')).toBeVisible();
  send[0]!('/mission/status', { ...status, state: 0, person: 0, distance_remaining: 0 });
  await expect(page.getByTestId('mission-place')).toHaveText('No destination');
});

test('says clearly when the microphone is denied', async ({ page }) => {
  await page.addInitScript(() => {
    navigator.mediaDevices.getUserMedia = () =>
      Promise.reject(new DOMException('denied', 'NotAllowedError'));
  });
  await page.goto('/?mock=1');
  await page.getByRole('button', { name: /Hold to talk/ }).click();
  await expect(page.getByRole('alert')).toContainText('Microphone access was denied');
});

test('speaks the rosbridge protocol and reconnects', async ({ page }) => {
  interface Packet {
    op: string;
    topic: string;
    type?: string;
    msg?: {
      data?: string;
      action?: number;
      sample_rate?: number;
      last?: boolean;
      samples?: number[];
    };
  }
  const packets: Packet[] = [];
  let connections = 0;
  let drop: (() => Promise<void>) | undefined;
  await page.routeWebSocket('ws://localhost:9090', (socket) => {
    connections++;
    drop = () => socket.close();
    socket.onMessage((data) => {
      const packet = JSON.parse(data as string) as Packet;
      packets.push(packet);
      if (packet.op === 'subscribe' && packet.topic === '/mission/status') {
        socket.send(
          JSON.stringify({
            op: 'publish',
            topic: '/mission/status',
            msg: { state: 1, place: 'area C', distance_remaining: 4.2, detail: 'On the way' },
          }),
        );
      }
    });
  });

  await page.goto('/');
  await expect(page.getByTestId('connection')).toHaveText('Connected');
  await expect(page.getByTestId('mock-badge')).toHaveCount(0);
  await expect(page.getByTestId('mission-place')).toHaveText('area C');
  await expect(page.getByTestId('distance')).toContainText('4.2');

  await page.keyboard.press('Escape');
  await page.keyboard.down('Space');
  await expect(page.getByText('Listening')).toBeVisible();
  await page.waitForTimeout(600);
  await page.keyboard.up('Space');

  await expect
    .poll(() => packets.some((p) => p.topic === '/voice/audio_in' && p.msg?.last === true))
    .toBe(true);
  expect(
    packets.some((p) => p.topic === '/voice/command' && p.op === 'publish' && p.msg?.action === 3),
  ).toBe(true);
  expect(packets).toContainEqual({
    op: 'advertise',
    topic: '/voice/audio_in',
    type: 'rover_interfaces/msg/AudioChunk',
  });
  const audio = packets.filter((p) => p.op === 'publish' && p.topic === '/voice/audio_in');
  const samples = audio.reduce((n, p) => n + p.msg!.samples!.length, 0);
  expect(audio.every((p) => p.msg!.sample_rate === 16000)).toBe(true);
  expect(samples).toBeGreaterThan(16000 * 0.3);
  expect(samples).toBeLessThan(16000 * 1.5);

  await drop!();
  await expect.poll(() => connections).toBe(2);
  await expect(page.getByTestId('connection')).toHaveText('Connected');
});
