import { useEffect, useRef } from 'react';
import type { World } from '../model/session';
import { usePanel } from '../panels';
import { heightColour, project } from './cloud';
import './map3d.css';

const VOXEL = 0.1; // m, as in map3d.launch.py

/** Draws the voxels far to near. Turns slowly by itself until somebody drags it. */
function View({ world }: { world: World }) {
  const ref = useRef<HTMLCanvasElement>(null);
  const angle = useRef({ azimuth: 0.7, elevation: 0.75, held: false });

  useEffect(() => {
    const canvas = ref.current!;
    const ctx = canvas.getContext('2d')!;
    const still = window.matchMedia('(prefers-reduced-motion: reduce)').matches;
    const draw = () => {
      const { width, height } = canvas;
      ctx.clearRect(0, 0, width, height);
      const v = world.voxels;
      canvas.dataset.voxels = String(v.length / 3);
      if (!v.length) return;
      let cx = 0;
      let cy = 0;
      for (let i = 0; i < v.length; i += 3) {
        cx += v[i]!;
        cy += v[i + 1]!;
      }
      cx /= v.length / 3;
      cy /= v.length / 3;
      let reach = 1;
      for (let i = 0; i < v.length; i += 3) {
        reach = Math.max(reach, Math.hypot(v[i]! - cx, v[i + 1]! - cy));
      }
      const { azimuth, elevation } = angle.current;
      const scale = (0.48 * width) / reach;
      const points = [];
      for (let i = 0; i < v.length; i += 3) {
        points.push(project(v[i]! - cx, v[i + 1]! - cy, v[i + 2]!, azimuth, elevation));
      }
      points.sort((a, b) => b.depth - a.depth);
      const side = Math.max(2, VOXEL * scale * 1.3);
      for (const p of points) {
        ctx.fillStyle = heightColour(p.z);
        ctx.fillRect(width / 2 + p.x * scale, height / 2 + p.y * scale, side, side);
      }
    };
    draw();
    const timer = setInterval(() => {
      if (!still && !angle.current.held) angle.current.azimuth += 0.02;
      draw();
    }, 100);

    const down = (e: PointerEvent) => {
      angle.current.held = true;
      canvas.setPointerCapture(e.pointerId);
    };
    const move = (e: PointerEvent) => {
      if (!angle.current.held || !canvas.hasPointerCapture(e.pointerId)) return;
      angle.current.azimuth += e.movementX * 0.01;
      const tilted = angle.current.elevation + e.movementY * 0.01;
      angle.current.elevation = Math.min(Math.PI / 2, Math.max(0.15, tilted));
    };
    canvas.addEventListener('pointerdown', down);
    canvas.addEventListener('pointermove', move);
    return () => {
      clearInterval(timer);
      canvas.removeEventListener('pointerdown', down);
      canvas.removeEventListener('pointermove', move);
    };
  }, [world]);

  return (
    <canvas
      ref={ref}
      width={900}
      height={640}
      role="img"
      aria-label="3D map, coloured by height. Drag to turn it."
    />
  );
}

export function Map3dPanel({ world }: { world: World }) {
  const [open, setOpen] = usePanel('map3d');
  return (
    <>
      <button
        type="button"
        className="map3d-button"
        aria-expanded={open}
        onClick={() => setOpen(!open)}
      >
        3D map
      </button>
      {open && (
        <aside className="map3d-page" aria-label="3D map">
          <header>
            <h2>3D map</h2>
            <button type="button" onClick={() => setOpen(false)}>
              Close
            </button>
          </header>
          <View world={world} />
          <p>
            What the depth camera has seen, coloured by height. Start the demo with{' '}
            <code>MAP3D=true</code>.
          </p>
        </aside>
      )}
    </>
  );
}
