import { useEffect, useRef, useState } from 'react';
import { outOfSight, sentence } from '../model/arm';
import { decodeImage } from '../model/image';
import type { Session } from '../model/session';
import { ARM_COLOURS, drawCamera, drawVacuum, drawSide } from './armRender';

const LEGEND = [
  ['Recognised', ARM_COLOURS.tag],
  ['Planned path', ARM_COLOURS.path],
  ['Target', ARM_COLOURS.target],
  ['Hand', ARM_COLOURS.arm],
] as const;

/** Fits the canvas to its box, in device pixels, and returns that box in CSS pixels. */
function fit(canvas: HTMLCanvasElement, ctx: CanvasRenderingContext2D) {
  const { width, height } = canvas.getBoundingClientRect();
  const ratio = window.devicePixelRatio || 1;
  const [w, h] = [Math.max(1, Math.round(width * ratio)), Math.max(1, Math.round(height * ratio))];
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  return { width, height };
}

/** What the arm sees, plans and feels. Mounted only while it is shown: see Session.watchArm. */
export function ArmPanel({
  session,
  onClose,
}: {
  session: Session;
  onClose: (() => void) | undefined;
}) {
  const cameraRef = useRef<HTMLCanvasElement>(null);
  const sideRef = useRef<HTMLCanvasElement>(null);
  const vacuumRef = useRef<HTMLCanvasElement>(null);
  const [text, setText] = useState({
    doing: 'Waiting for /arm/view',
    vacuum: '',
    time: '',
    blind: false,
  });

  useEffect(() => {
    const feed = session.watchArm();
    const canvases = [cameraRef, sideRef, vacuumRef].map((ref) => ref.current!);
    const [camera, side, vacuum] = canvases.map((canvas) => canvas.getContext('2d')!);
    let image: ImageBitmap | null = null;
    let busy = false;
    let disposed = false;
    let dirty = true;
    let drawn = -1;
    let frame = 0;

    const offImage = session.onImage('robot', (message) => {
      if (busy) return;
      busy = true;
      decodeImage(message)
        .then((bitmap) => {
          image?.close();
          image = disposed ? null : bitmap;
          if (disposed) bitmap.close();
          dirty = true;
        })
        .catch((error: unknown) => {
          console.warn('Could not decode camera frame', error);
        })
        .finally(() => {
          busy = false;
        });
    });
    const resize = new ResizeObserver(() => {
      dirty = true;
    });
    for (const canvas of canvases) resize.observe(canvas);

    const render = () => {
      frame = requestAnimationFrame(render);
      if (!dirty && drawn === feed.version) return;
      dirty = false;
      drawn = feed.version;
      const { view } = feed;
      const holding = session.ui.get().arm?.holding ?? '';
      drawCamera(camera!, fit(canvases[0]!, camera!), image, feed);
      drawSide(side!, fit(canvases[1]!, side!), view, holding);
      drawVacuum(vacuum!, fit(canvases[2]!, vacuum!), feed);
      if (!view) return;
      const next = {
        doing: sentence(view.stage, view.item, holding),
        vacuum: `${view.vacuum.toFixed(0)} kPa`,
        time: `${view.header.stamp.sec} s simulated`,
        blind: image !== null && outOfSight(view, image),
      };
      const keys = Object.keys(next) as (keyof typeof next)[];
      setText((old) => (keys.every((key) => old[key] === next[key]) ? old : next));
    };
    render();

    return () => {
      disposed = true;
      cancelAnimationFrame(frame);
      offImage();
      resize.disconnect();
      feed.close();
      image?.close();
    };
  }, [session]);

  return (
    <section className="panel arm-panel" aria-label="Arm">
      <div className="arm-head">
        <p className="arm-doing" data-testid="arm-doing">
          {text.doing}
        </p>
        <ul className="arm-legend">
          {LEGEND.map(([name, colour]) => (
            <li key={name}>
              <span className="swatch" style={{ background: colour }} />
              {name}
            </li>
          ))}
        </ul>
        <span className="mono meta">{text.time}</span>
        {onClose && (
          <button type="button" className="button" onClick={onClose}>
            Show the map
          </button>
        )}
      </div>
      <div className="arm-camera">
        <canvas
          ref={cameraRef}
          role="img"
          aria-label="Robot camera with recognised signs, the planned path of the hand and its target"
          data-testid="arm-camera"
        />
        {text.blind && (
          <p className="arm-note" data-testid="arm-blind">
            Too close to see the box. Reaching for where it was measured.
          </p>
        )}
      </div>
      <figure className="arm-side">
        <figcaption>
          <h2>From the side</h2>
        </figcaption>
        <canvas ref={sideRef} role="img" aria-label="The arm from the side, as its joints report" />
      </figure>
      <figure className="arm-vacuum">
        <figcaption>
          <h2>Vacuum in the cups</h2>
          <span className="mono" data-testid="arm-vacuum">
            {text.vacuum}
          </span>
        </figcaption>
        <canvas
          ref={vacuumRef}
          role="img"
          aria-label="Vacuum in the suction cups over the last minute; above the dashed line a box is on them"
        />
      </figure>
    </section>
  );
}
