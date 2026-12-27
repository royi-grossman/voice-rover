import type { Page, WebSocketRoute } from '@playwright/test';

export interface Packet {
  op: string;
  topic: string;
  msg?: { action?: number; last?: boolean };
}

/** Stands in for rosbridge with a robot that is on its way to area C. */
export class FakeRobot {
  readonly packets: Packet[] = [];
  connections = 0;
  /** Whether a STOP makes it stop. */
  obeys = true;
  /** Whether new connections are accepted. */
  reachable = true;
  private state = 1;
  private socket: WebSocketRoute | undefined;
  private timer: ReturnType<typeof setInterval> | undefined;

  async attach(page: Page): Promise<void> {
    await page.routeWebSocket(/:9090/, (socket) => {
      if (!this.reachable) {
        void socket.close();
        return;
      }
      this.connections++;
      this.socket = socket;
      this.talk();
      socket.onMessage((data) => {
        const packet = JSON.parse(data as string) as Packet;
        this.packets.push(packet);
        if (packet.topic !== '/voice/command' || packet.op !== 'publish') return;
        this.send('/voice/command', packet.msg!);
        if (this.obeys && packet.msg?.action === 3) this.state = 0;
      });
    });
    page.on('close', () => {
      this.fallSilent();
    });
  }

  send(topic: string, msg: object): void {
    this.socket?.send(JSON.stringify({ op: 'publish', topic, msg }));
  }

  /** Reports its transforms and status, like a running robot. */
  talk(): void {
    clearInterval(this.timer);
    this.timer = setInterval(() => {
      const moving = this.state === 1;
      this.send('/tf', { transforms: [] });
      this.send('/mission/status', {
        state: this.state,
        place: moving ? 'area C' : '',
        distance_remaining: moving ? 4.2 : 0,
        detail: moving ? 'On the way' : 'stopped',
      });
    }, 250);
  }

  /** The network dies without closing the connection. */
  fallSilent(): void {
    clearInterval(this.timer);
  }

  async drop(): Promise<void> {
    this.reachable = false;
    this.fallSilent();
    await this.socket?.close();
  }

  get stops(): number {
    return this.packets.filter((p) => p.op === 'publish' && p.msg?.action === 3).length;
  }
}
