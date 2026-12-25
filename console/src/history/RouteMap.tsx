import { useEffect, useRef } from 'react';
import { paintGrid } from '../model/grid';
import type { World } from '../model/session';
import { fitBounds, worldToScreen } from '../model/view';
import type { Mission } from './history';

/** The route of one mission over the map as it is now. */
export function RouteMap({ world, mission }: { world: World; mission: Mission }) {
  const ref = useRef<HTMLCanvasElement>(null);

  useEffect(() => {
    const canvas = ref.current!;
    const ctx = canvas.getContext('2d')!;
    const size = { width: canvas.width, height: canvas.height };
    ctx.clearRect(0, 0, size.width, size.height);
    const points = mission.route.map(([x, y]) => ({ x, y }));
    const xs = points.map((p) => p.x);
    const ys = points.map((p) => p.y);
    const bounds = world.known ?? {
      minX: Math.min(...xs) - 1,
      maxX: Math.max(...xs) + 1,
      minY: Math.min(...ys) - 1,
      maxY: Math.max(...ys) + 1,
    };
    if (!points.length) return;
    const view = fitBounds(bounds, size, { x: 12, y: 12 });
    const { grid } = world;
    if (grid) {
      const bitmap = document.createElement('canvas');
      bitmap.width = grid.width;
      bitmap.height = grid.height;
      const target = bitmap.getContext('2d')!;
      const image = target.createImageData(grid.width, grid.height);
      paintGrid(grid, image.data);
      target.putImageData(image, 0, 0);
      const origin = worldToScreen(view, size, grid.origin);
      const cell = grid.resolution * view.scale;
      ctx.drawImage(
        bitmap,
        origin.x,
        origin.y - grid.height * cell,
        grid.width * cell,
        grid.height * cell,
      );
    }
    const at = points.map((p) => worldToScreen(view, size, p));
    ctx.strokeStyle = '#f5b74a';
    ctx.lineWidth = 4;
    ctx.lineJoin = 'round';
    ctx.beginPath();
    at.forEach((p, i) => (i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y)));
    ctx.stroke();
    for (const [p, colour] of [
      [at[0]!, '#3dd6c6'],
      [at[at.length - 1]!, '#ff7a70'],
    ] as const) {
      ctx.fillStyle = colour;
      ctx.beginPath();
      ctx.arc(p.x, p.y, 7, 0, 2 * Math.PI);
      ctx.fill();
    }
  }, [world, mission]);

  return (
    <canvas
      ref={ref}
      width={640}
      height={420}
      role="img"
      aria-label="Route of the mission, from the green to the red dot"
    />
  );
}
