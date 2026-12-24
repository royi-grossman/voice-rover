import { peopleAt, raySegment, SEGMENTS, SIGNS, WORLD, type Material, type Sign } from './world';

const WIDTH = 640;
const HEIGHT = 480;
const COLUMN = 2;
const FOCAL = WIDTH / 2 / Math.tan((34 * Math.PI) / 180);
const EYE = 0.6;
const HORIZON = HEIGHT / 2;

const HEIGHTS: Record<Material, number> = { wall: 2.6, rack: 2.2, table: 0.85, crate: 0.55 };
const COLOURS: Record<Material, [number, number, number]> = {
  wall: [150, 156, 160],
  rack: [58, 84, 132],
  table: [146, 112, 74],
  crate: [170, 132, 82],
};
const CARTONS = ['#a9845a', '#8f7049', '#bb9a6c', '#7d8a94', '#9c7a52'];

const shade = ([r, g, b]: [number, number, number], distance: number, facing: number) => {
  const k = Math.max(0.28, 1 - distance / 16) * facing;
  return `rgb(${Math.round(r * k)},${Math.round(g * k)},${Math.round(b * k)})`;
};

export interface CameraPose {
  x: number;
  y: number;
  yaw: number;
}

/** Draws a simple first-person view of the simulated warehouse. */
export class MockCamera {
  private readonly canvas = document.createElement('canvas');
  private readonly ctx: CanvasRenderingContext2D;
  private readonly depth = new Float64Array(WIDTH / COLUMN);
  /** Nearest pallet or table in each column: how far, and where its top is on screen. */
  private readonly low = Array.from({ length: WIDTH / COLUMN }, () => ({ d: Infinity, top: 0 }));

  constructor() {
    this.canvas.width = WIDTH;
    this.canvas.height = HEIGHT;
    this.ctx = this.canvas.getContext('2d')!;
  }

  /** Returns the frame as base64 JPEG, as a CompressedImage carries it. */
  render(pose: CameraPose, time: number): string {
    this.backdrop(pose);
    this.walls(pose);
    for (const sign of SIGNS) this.sign(pose, sign);
    for (const person of peopleAt(time)) this.person(pose, person.x, person.y);
    this.ctx.fillStyle = 'rgba(255,255,255,0.55)';
    this.ctx.font = '600 14px ui-monospace, monospace';
    this.ctx.textAlign = 'left';
    this.ctx.fillText('SIMULATED CAMERA', 12, HEIGHT - 12);
    return this.canvas.toDataURL('image/jpeg', 0.82).split(',')[1]!;
  }

  private backdrop(pose: CameraPose): void {
    const { ctx } = this;
    const sky = ctx.createLinearGradient(0, 0, 0, HORIZON);
    sky.addColorStop(0, '#1b222b');
    sky.addColorStop(1, '#3a434d');
    ctx.fillStyle = sky;
    ctx.fillRect(0, 0, WIDTH, HORIZON);
    const floor = ctx.createLinearGradient(0, HORIZON, 0, HEIGHT);
    floor.addColorStop(0, '#3b3d40');
    floor.addColorStop(1, '#77797a');
    ctx.fillStyle = floor;
    ctx.fillRect(0, HORIZON, WIDTH, HORIZON);

    // Expansion joints every 2 m give the floor its sense of depth.
    ctx.strokeStyle = 'rgba(20,22,25,0.45)';
    ctx.lineWidth = 1.5;
    for (let x = WORLD.minX; x <= WORLD.maxX; x += 2) {
      this.floorLine(pose, x, WORLD.minY, x, WORLD.maxY);
    }
    for (let y = WORLD.minY; y <= WORLD.maxY; y += 2) {
      this.floorLine(pose, WORLD.minX, y, WORLD.maxX, y);
    }
  }

  /** Camera-relative coordinates: forward and leftward distance. */
  private local(pose: CameraPose, x: number, y: number): [number, number] {
    const dx = x - pose.x;
    const dy = y - pose.y;
    const c = Math.cos(pose.yaw);
    const s = Math.sin(pose.yaw);
    return [c * dx + s * dy, -s * dx + c * dy];
  }

  private floorLine(pose: CameraPose, ax: number, ay: number, bx: number, by: number): void {
    const a = this.local(pose, ax, ay);
    const b = this.local(pose, bx, by);
    const near = 0.2;
    if (a[0] < near && b[0] < near) return;
    for (const [p, q] of [
      [a, b],
      [b, a],
    ] as const) {
      if (p[0] < near) {
        const t = (near - p[0]) / (q[0] - p[0]);
        p[1] += (q[1] - p[1]) * t;
        p[0] = near;
      }
    }
    this.ctx.beginPath();
    this.ctx.moveTo(WIDTH / 2 - (a[1] / a[0]) * FOCAL, HORIZON + (EYE / a[0]) * FOCAL);
    this.ctx.lineTo(WIDTH / 2 - (b[1] / b[0]) * FOCAL, HORIZON + (EYE / b[0]) * FOCAL);
    this.ctx.stroke();
  }

  private walls(pose: CameraPose): void {
    const { ctx } = this;
    for (let i = 0; i < this.depth.length; i++) {
      const px = i * COLUMN + COLUMN / 2;
      const rel = Math.atan((WIDTH / 2 - px) / FOCAL);
      const angle = pose.yaw + rel;
      const dx = Math.cos(angle);
      const dy = Math.sin(angle);
      const hits = SEGMENTS.map((s) => ({ s, t: raySegment(pose.x, pose.y, dx, dy, s) }))
        .filter((h) => h.t < Infinity)
        .sort((a, b) => b.t - a.t);
      this.depth[i] = Infinity;
      this.low[i] = { d: Infinity, top: HEIGHT };
      for (const { s, t } of hits) {
        const d = Math.max(0.15, t * Math.cos(rel));
        const k = FOCAL / d;
        const top = HORIZON - (HEIGHTS[s.material] - EYE) * k;
        const bottom = HORIZON + EYE * k;
        const horizontal = s.ay === s.by;
        const facing = horizontal ? 1 : 0.78;
        const u = horizontal ? pose.x + dx * t : pose.y + dy * t;
        const x = i * COLUMN;
        const fill = (from: number, to: number, colour: string) => {
          ctx.fillStyle = colour;
          ctx.fillRect(x, from, COLUMN, to - from);
        };
        if (s.material === 'rack') {
          const post = Math.abs(u - Math.round(u / 1.5) * 1.5) < 0.05;
          fill(top, bottom, shade([24, 28, 36], d, facing));
          for (let level = 0; level < 3; level++) {
            const base = HORIZON + (EYE - 0.12 - level * 0.7) * k;
            const slot = Math.floor(u / 0.55) * 7 + level * 13;
            const tall = 0.34 + 0.05 * (((slot % 5) + 5) % 5);
            const gap = Math.abs(u / 0.55 - Math.floor(u / 0.55) - 0.5) > 0.43;
            if (!gap) {
              const colour = CARTONS[((slot % CARTONS.length) + CARTONS.length) % CARTONS.length]!;
              fill(base - tall * k, base, colour);
              fill(base - tall * k, base, `rgba(10,12,18,${Math.min(0.7, d / 16 + 1 - facing)})`);
            }
            fill(base, base + 0.07 * k, shade([214, 120, 40], d, facing));
          }
          if (post) fill(top, bottom, shade(COLOURS.rack, d, facing));
        } else {
          fill(top, bottom, shade(COLOURS[s.material], d, facing));
          fill(top, top + Math.max(1, 0.04 * k), 'rgba(255,255,255,0.18)');
          if (s.material === 'wall')
            fill(bottom - 0.14 * k, bottom, shade([190, 158, 40], d, facing));
        }
        if (s.material === 'wall' || s.material === 'rack') this.depth[i] = d;
        else this.low[i] = { d, top };
      }
    }
  }

  private visible(screenX: number, distance: number): boolean {
    const column = Math.floor(screenX / COLUMN);
    return (this.depth[column] ?? Infinity) > distance - 0.3;
  }

  private sign(pose: CameraPose, sign: Sign): void {
    const [forward, left] = this.local(pose, sign.x, sign.y);
    if (forward < 0.5 || forward > 11) return;
    const x = WIDTH / 2 - (left / forward) * FOCAL;
    if (x < -40 || x > WIDTH + 40 || !this.visible(x, forward)) return;
    const size = (0.62 / forward) * FOCAL;
    const y = HORIZON - ((1.0 - EYE) / forward) * FOCAL - size / 2;
    const { ctx } = this;
    ctx.fillStyle = '#eef1f2';
    ctx.fillRect(x - size * 0.6, y - size * 0.45, size * 1.2, size * 1.75);
    ctx.fillStyle = '#111';
    ctx.textAlign = 'center';
    ctx.font = `700 ${Math.max(8, size * (sign.label.length > 1 ? 0.3 : 0.42))}px sans-serif`;
    ctx.fillText(sign.label, x, y - size * 0.06);
    // A tag-like pattern: black border around a fixed 4 x 4 code.
    const top = y + size * 0.14;
    ctx.fillRect(x - size / 2, top, size, size);
    const cell = size / 8;
    const seed = sign.label.charCodeAt(0) * 2654435761;
    ctx.fillStyle = '#eef1f2';
    for (let r = 0; r < 4; r++) {
      for (let c = 0; c < 4; c++) {
        if ((seed >>> (r * 4 + c)) & 1) {
          ctx.fillRect(x - size / 2 + (c + 2) * cell, top + (r + 2) * cell, cell + 0.5, cell + 0.5);
        }
      }
    }
  }

  private person(pose: CameraPose, px: number, py: number): void {
    const [forward, left] = this.local(pose, px, py);
    if (forward < 0.4) return;
    const x = WIDTH / 2 - (left / forward) * FOCAL;
    if (x < -40 || x > WIDTH + 40 || !this.visible(x, forward)) return;
    const k = FOCAL / forward;
    const feet = HORIZON + EYE * k;
    const { ctx } = this;
    // Hide the legs of someone standing behind a pallet.
    ctx.save();
    ctx.beginPath();
    this.low.forEach((low, i) => {
      ctx.rect(i * COLUMN, 0, COLUMN, low.d < forward ? low.top : HEIGHT);
    });
    ctx.clip();
    ctx.fillStyle = '#23282f';
    ctx.fillRect(x - 0.15 * k, feet - 0.85 * k, 0.12 * k, 0.85 * k);
    ctx.fillRect(x + 0.03 * k, feet - 0.85 * k, 0.12 * k, 0.85 * k);
    ctx.fillStyle = '#e08a2c';
    ctx.fillRect(x - 0.22 * k, feet - 1.5 * k, 0.44 * k, 0.68 * k);
    ctx.fillStyle = '#d8d0c6';
    ctx.fillRect(x - 0.22 * k, feet - 1.2 * k, 0.44 * k, 0.05 * k);
    ctx.beginPath();
    ctx.arc(x, feet - 1.64 * k, 0.13 * k, 0, 2 * Math.PI);
    ctx.fill();
    ctx.restore();
  }
}
