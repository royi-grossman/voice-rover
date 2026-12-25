import type { CDPSession, Locator, Page } from '@playwright/test';

interface Finger {
  x: number;
  y: number;
}

/** Real touch input with several fingers, which Playwright's own touchscreen cannot do. */
export class Touch {
  private readonly fingers = new Map<number, Finger>();

  private constructor(private readonly cdp: CDPSession) {}

  static async on(page: Page): Promise<Touch> {
    return new Touch(await page.context().newCDPSession(page));
  }

  async down(id: number, target: Locator): Promise<void> {
    const box = (await target.boundingBox())!;
    this.fingers.set(id, { x: box.x + box.width / 2, y: box.y + box.height / 2 });
    await this.dispatch('touchStart');
  }

  async slide(id: number, dx: number, dy: number): Promise<void> {
    const from = this.fingers.get(id)!;
    this.fingers.set(id, { x: from.x + dx, y: from.y + dy });
    await this.dispatch('touchMove');
  }

  async up(id: number): Promise<void> {
    this.fingers.delete(id);
    await this.dispatch('touchEnd');
  }

  private async dispatch(type: 'touchStart' | 'touchMove' | 'touchEnd'): Promise<void> {
    const touchPoints = [...this.fingers].map(([id, at]) => ({ id, ...at }));
    await this.cdp.send('Input.dispatchTouchEvent', { type, touchPoints });
  }
}
