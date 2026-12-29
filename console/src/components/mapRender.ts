import { HeatPainter } from '../heatmap/paint';
import { drawZones, type Draft } from '../zones/zones';
import { drawItems } from '../inventory/inventory';
import { paintGrid } from '../model/grid';
import type { World } from '../model/session';
import { scaleBar, worldToScreen, type Point, type Size, type View } from '../model/view';
import { MissionState, PlaceSource } from '../ros/types';

export const MAP_COLOURS = {
  backdrop: '#0b1016',
  gridLine: 'rgba(130,160,190,0.075)',
  robot: '#3dd6c6',
  path: '#f5b74a',
  trail: '#8d7cf6',
  scan: '#ff7a70',
  place: '#8ab4ff',
  home: '#c3ccd6',
  person: '#f28bd0',
} as const;

const LABEL_FONT = '600 12px "Inter Variable", system-ui, sans-serif';

export interface Goal {
  place: string;
  person: number;
  state: number;
}

/** Draws the map view. Keeps an offscreen bitmap of the grid, one pixel per cell. */
export class MapPainter {
  private readonly bitmap = document.createElement('canvas');
  private painted = -1;
  private readonly heat = new HeatPainter();
  showHeat = false;
  /** The zone being drawn. */
  draft: Draft | null = null;

  draw(
    ctx: CanvasRenderingContext2D,
    size: Size,
    view: View,
    world: World,
    goal: Goal | null,
  ): void {
    ctx.fillStyle = MAP_COLOURS.backdrop;
    ctx.fillRect(0, 0, size.width, size.height);
    this.metricGrid(ctx, size, view);
    this.occupancy(ctx, size, view, world);
    const at = (p: Point) => worldToScreen(view, size, p);
    if (this.showHeat) this.heat.draw(ctx, size, view, world.heat);
    drawZones(ctx, this.draft ? [...world.zones, this.draft] : world.zones, at);
    this.trail(ctx, world, at);
    this.path(ctx, world, at);
    this.scan(ctx, view, world, at);
    drawItems(ctx, world.items, at, world.found);
    this.places(ctx, size, world, goal, at);
    this.people(ctx, view, world, goal, at);
    this.robot(ctx, view, world, at);
    this.ruler(ctx, size, view);
  }

  private metricGrid(ctx: CanvasRenderingContext2D, size: Size, view: View): void {
    const step = view.scale >= 28 ? 1 : 5;
    const spacing = step * view.scale;
    const origin = worldToScreen(view, size, { x: 0, y: 0 });
    ctx.strokeStyle = MAP_COLOURS.gridLine;
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = ((origin.x % spacing) + spacing) % spacing; x < size.width; x += spacing) {
      ctx.moveTo(Math.round(x) + 0.5, 0);
      ctx.lineTo(Math.round(x) + 0.5, size.height);
    }
    for (let y = ((origin.y % spacing) + spacing) % spacing; y < size.height; y += spacing) {
      ctx.moveTo(0, Math.round(y) + 0.5);
      ctx.lineTo(size.width, Math.round(y) + 0.5);
    }
    ctx.stroke();
  }

  private occupancy(ctx: CanvasRenderingContext2D, size: Size, view: View, world: World): void {
    const { grid } = world;
    if (!grid) return;
    if (this.painted !== world.gridVersion) {
      this.painted = world.gridVersion;
      if (this.bitmap.width !== grid.width || this.bitmap.height !== grid.height) {
        this.bitmap.width = grid.width;
        this.bitmap.height = grid.height;
      }
      const target = this.bitmap.getContext('2d')!;
      const image = target.createImageData(grid.width, grid.height);
      paintGrid(grid, image.data);
      target.putImageData(image, 0, 0);
    }
    const origin = worldToScreen(view, size, grid.origin);
    const cell = grid.resolution * view.scale;
    ctx.save();
    ctx.translate(origin.x, origin.y);
    ctx.rotate(-grid.origin.yaw);
    // Nearest-neighbour keeps walls crisp; smooth only when cells are smaller than a pixel.
    ctx.imageSmoothingEnabled = cell * window.devicePixelRatio < 1;
    ctx.drawImage(this.bitmap, 0, -grid.height * cell, grid.width * cell, grid.height * cell);
    ctx.restore();
  }

  private trail(ctx: CanvasRenderingContext2D, world: World, at: (p: Point) => Point): void {
    const { trail } = world;
    ctx.save();
    ctx.strokeStyle = MAP_COLOURS.trail;
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    // Older sections fade out.
    const bands = 5;
    for (let band = 0; band < bands; band++) {
      const from = Math.floor((band * trail.length) / bands);
      const to = Math.floor(((band + 1) * trail.length) / bands);
      ctx.globalAlpha = 0.2 + (0.6 * (band + 1)) / bands;
      ctx.beginPath();
      let drawing = false;
      for (let i = Math.max(0, from - 1); i < to; i++) {
        const p = trail[i];
        if (!p) {
          drawing = false;
          continue;
        }
        const s = at(p);
        if (drawing) ctx.lineTo(s.x, s.y);
        else ctx.moveTo(s.x, s.y);
        drawing = true;
      }
      ctx.stroke();
    }
    ctx.restore();
  }

  private path(ctx: CanvasRenderingContext2D, world: World, at: (p: Point) => Point): void {
    if (world.path.length < 2) return;
    const points = world.path.map(at);
    ctx.save();
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.beginPath();
    points.forEach((p, i) => {
      if (i) ctx.lineTo(p.x, p.y);
      else ctx.moveTo(p.x, p.y);
    });
    ctx.strokeStyle = 'rgba(245,183,74,0.22)';
    ctx.lineWidth = 10;
    ctx.stroke();
    ctx.strokeStyle = MAP_COLOURS.path;
    ctx.lineWidth = 3;
    ctx.stroke();
    const end = points[points.length - 1]!;
    ctx.fillStyle = MAP_COLOURS.path;
    ctx.beginPath();
    ctx.arc(end.x, end.y, 5, 0, 2 * Math.PI);
    ctx.fill();
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(end.x, end.y, 11, 0, 2 * Math.PI);
    ctx.stroke();
    ctx.restore();
  }

  private scan(
    ctx: CanvasRenderingContext2D,
    view: View,
    world: World,
    at: (p: Point) => Point,
  ): void {
    const dot = Math.max(2.4, Math.min(4, view.scale * 0.055));
    ctx.fillStyle = MAP_COLOURS.scan;
    for (const p of world.scan) {
      const s = at(p);
      ctx.fillRect(s.x - dot / 2, s.y - dot / 2, dot, dot);
    }
  }

  private places(
    ctx: CanvasRenderingContext2D,
    size: Size,
    world: World,
    goal: Goal | null,
    at: (p: Point) => Point,
  ): void {
    ctx.save();
    ctx.font = LABEL_FONT;
    ctx.textBaseline = 'middle';
    ctx.textAlign = 'center';
    for (const place of world.places) {
      const s = at(place.pose.position);
      const colour = place.source === PlaceSource.START ? MAP_COLOURS.home : MAP_COLOURS.place;
      const targeted =
        goal !== null &&
        goal.place === place.name &&
        (goal.state === MissionState.NAVIGATING || goal.state === MissionState.PAUSED);
      const accent = targeted ? MAP_COLOURS.path : colour;

      ctx.fillStyle = MAP_COLOURS.backdrop;
      ctx.strokeStyle = accent;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(s.x, s.y - 7);
      ctx.lineTo(s.x + 7, s.y);
      ctx.lineTo(s.x, s.y + 7);
      ctx.lineTo(s.x - 7, s.y);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      const label = place.name;
      const width = ctx.measureText(label).width + 16;
      const y = s.y - 22;
      // Keep the label readable when its marker is near the edge of the view.
      const inView = s.x >= 0 && s.x <= size.width;
      const x = inView ? Math.min(size.width - width / 2 - 3, Math.max(width / 2 + 3, s.x)) : s.x;
      ctx.fillStyle = 'rgba(12,18,26,0.88)';
      ctx.beginPath();
      ctx.roundRect(x - width / 2, y - 10, width, 20, 5);
      ctx.fill();
      ctx.lineWidth = 1;
      ctx.strokeStyle = targeted ? accent : 'rgba(138,180,255,0.35)';
      ctx.stroke();
      ctx.fillStyle = accent;
      ctx.fillText(label, x, y + 0.5);
    }
    ctx.restore();
  }

  /** People, with a line to where they will be in a second. The followed one has a ring and a label. */
  private people(
    ctx: CanvasRenderingContext2D,
    view: View,
    world: World,
    goal: Goal | null,
    at: (p: Point) => Point,
  ): void {
    const radius = Math.max(6, 0.22 * view.scale);
    ctx.save();
    ctx.strokeStyle = MAP_COLOURS.person;
    ctx.lineWidth = 2;
    for (const person of world.people) {
      const s = at(person);
      const ahead = at({ x: person.x + person.vx, y: person.y + person.vy });
      // Faint while the robot only predicts where they are.
      ctx.globalAlpha = person.seen ? 1 : 0.45;
      ctx.beginPath();
      ctx.moveTo(s.x, s.y);
      ctx.lineTo(ahead.x, ahead.y);
      ctx.stroke();
      ctx.fillStyle = MAP_COLOURS.person;
      ctx.beginPath();
      ctx.arc(s.x, s.y, radius, 0, 2 * Math.PI);
      ctx.fill();
      if (!goal || goal.person !== person.id) continue;
      ctx.beginPath();
      ctx.arc(s.x, s.y, radius + 6, 0, 2 * Math.PI);
      ctx.stroke();
      ctx.font = LABEL_FONT;
      ctx.textAlign = 'center';
      ctx.fillText('Following', s.x, s.y - radius - 14);
    }
    ctx.restore();
  }

  private robot(
    ctx: CanvasRenderingContext2D,
    view: View,
    world: World,
    at: (p: Point) => Point,
  ): void {
    const pose = world.robot();
    if (!pose) return;
    const s = at(pose);
    const radius = Math.max(9, 0.285 * view.scale);
    ctx.save();
    ctx.translate(s.x, s.y);
    ctx.rotate(-pose.yaw);
    ctx.fillStyle = 'rgba(61,214,198,0.13)';
    ctx.beginPath();
    ctx.arc(0, 0, radius * 2.1, 0, 2 * Math.PI);
    ctx.fill();
    ctx.fillStyle = '#0c1a1c';
    ctx.strokeStyle = MAP_COLOURS.robot;
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(0, 0, radius, 0, 2 * Math.PI);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = MAP_COLOURS.robot;
    ctx.beginPath();
    ctx.moveTo(radius * 0.78, 0);
    ctx.lineTo(-radius * 0.45, radius * 0.55);
    ctx.lineTo(-radius * 0.18, 0);
    ctx.lineTo(-radius * 0.45, -radius * 0.55);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  private ruler(ctx: CanvasRenderingContext2D, size: Size, view: View): void {
    const { metres, pixels } = scaleBar(view.scale);
    const x = 16;
    const y = size.height - 18;
    ctx.save();
    ctx.strokeStyle = '#c3ccd6';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(x, y - 5);
    ctx.lineTo(x, y);
    ctx.lineTo(x + pixels, y);
    ctx.lineTo(x + pixels, y - 5);
    ctx.stroke();
    ctx.fillStyle = '#c3ccd6';
    ctx.font = '500 11px "JetBrains Mono Variable", ui-monospace, monospace';
    ctx.fillText(`${metres} m`, x + pixels + 8, y + 1);
    ctx.restore();
  }
}
