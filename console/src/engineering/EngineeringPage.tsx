import { useEffect, useRef, useState } from 'react';
import type { Session, UiState } from '../model/session';
import { missionState } from '../model/format';
import { usePanel } from '../panels';
import type { CompressedImage, EngineeringView } from '../ros/types';
import { COLOURS, drawCamera, drawTimeline, Surroundings } from './draw';
import { freshness } from './feed';
import './engineering.css';

const LEGEND = [
  ['Lidar', COLOURS.lidar],
  ['Cost: too close', '#ff5e8d'],
  ['Path', COLOURS.path],
  ['Considered', COLOURS.candidate],
  ['Chosen', COLOURS.chosen],
  ['Person', COLOURS.person],
] as const;

export function EngineeringButton() {
  const [open, setOpen] = usePanel('engineering');
  return (
    <button
      type="button"
      className="engineering-button"
      aria-pressed={open}
      onClick={() => setOpen(!open)}
    >
      Engineering
    </button>
  );
}

const decode = ({ data, format }: CompressedImage): Promise<ImageBitmap> => {
  const bytes = Uint8Array.from(atob(data), (c) => c.charCodeAt(0));
  const type = format.includes('png') ? 'image/png' : 'image/jpeg';
  return createImageBitmap(new Blob([bytes], { type }));
};

/** Fits the canvas to its box in device pixels. Returns the box in CSS pixels. */
function fit(canvas: HTMLCanvasElement, ctx: CanvasRenderingContext2D) {
  const { width, height } = canvas.getBoundingClientRect();
  const ratio = window.devicePixelRatio || 1;
  const w = Math.max(1, Math.round(width * ratio));
  const h = Math.max(1, Math.round(height * ratio));
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w;
    canvas.height = h;
  }
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  return { width, height };
}

/** What the robot perceives and considers, around itself. Mounted only while it is shown. */
export function EngineeringPage({
  session,
  ui,
  capture,
}: {
  session: Session;
  ui: UiState;
  capture: boolean;
}) {
  const [, setOpen] = usePanel('engineering');
  const aroundRef = useRef<HTMLCanvasElement>(null);
  const cameraRef = useRef<HTMLCanvasElement>(null);
  const timeRef = useRef<HTMLCanvasElement>(null);
  const [view, setView] = useState<EngineeringView | null>(null);

  useEffect(() => {
    const feed = session.watchEngineering();
    const surroundings = new Surroundings();
    const canvases = [aroundRef, cameraRef, timeRef].map((ref) => ref.current!);
    const [around, camera, time] = canvases.map((canvas) => canvas.getContext('2d')!);
    let image: ImageBitmap | null = null;
    let busy = false;
    let disposed = false;
    let dirty = true;
    let drawn = '';
    let shown: EngineeringView | null = null;
    let frame = 0;

    const offImage = session.onImage('robot', (message) => {
      if (busy) return;
      busy = true;
      decode(message)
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
      const version = `${feed.version} ${session.world.version}`;
      if (!dirty && drawn === version) return;
      dirty = false;
      drawn = version;
      surroundings.draw(around!, fit(canvases[0]!, around!), session.world, feed);
      drawCamera(camera!, fit(canvases[1]!, camera!), image, session.world, feed);
      drawTimeline(time!, fit(canvases[2]!, time!), feed);
      if (feed.view !== shown) {
        shown = feed.view;
        setView(shown);
      }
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

  const { mission } = ui;
  const state = mission ? missionState(mission.state) : null;
  const considered = view?.points ? view.candidates.length / 2 / view.points : 0;
  const slowed = view ? view.wanted_speed - view.sent_speed > 0.08 : false;

  return (
    <main className="engineering" aria-label="Engineering view">
      <section className="panel eng-around" aria-label="Around the robot">
        <canvas
          ref={aroundRef}
          role="img"
          aria-label="The robot from above: lidar, costs, path, considered and chosen motions, people"
        />
        <div className="eng-title">
          <h2>What the robot perceives and considers</h2>
          <p className="eng-state" data-testid="eng-state">
            <span className={`state tone-${state?.tone ?? 'neutral'}`}>
              {state?.label ?? 'No status'}
            </span>
            {mission?.detail}
          </p>
        </div>
        {!capture && (
          <button type="button" className="button eng-close" onClick={() => setOpen(false)}>
            Back to the map
          </button>
        )}
        <ul className="eng-legend">
          {LEGEND.map(([name, colour]) => (
            <li key={name}>
              <span className="swatch" style={{ background: colour }} />
              {name}
            </li>
          ))}
        </ul>
      </section>

      <section className="panel eng-camera" aria-label="Camera">
        <canvas
          ref={cameraRef}
          role="img"
          aria-label="Robot camera with signs and tracked people"
        />
      </section>

      <section className="panel eng-numbers" aria-label="Timing">
        <h2>Inputs</h2>
        <table data-testid="eng-inputs">
          <thead>
            <tr>
              <th scope="col">Source</th>
              <th scope="col">Rate</th>
              <th scope="col">Age</th>
            </tr>
          </thead>
          <tbody>
            {view?.streams.map((name, i) => {
              const [rate, age] = [view.rates[i]!, view.ages[i]!];
              const fresh = freshness(rate, age);
              return (
                <tr key={name} className={`fresh-${fresh}`}>
                  <th scope="row">{name}</th>
                  <td className="mono">{rate > 0 ? `${rate.toFixed(1)} Hz` : 'idle'}</td>
                  <td className="mono">{age < 0 ? '' : `${age.toFixed(2)} s`}</td>
                </tr>
              );
            })}
          </tbody>
        </table>
        <h2>Controller</h2>
        <dl>
          <dt>Motions considered</dt>
          <dd className="mono" data-testid="eng-considered">
            {considered ? `800, ${considered} shown` : 'standing by'}
          </dd>
          <dt>Speed asked for</dt>
          <dd className="mono">{view ? `${view.wanted_speed.toFixed(2)} m/s` : ''}</dd>
          <dt>Speed let through</dt>
          <dd className={slowed ? 'mono slowed' : 'mono'} data-testid="eng-sent">
            {view ? `${view.sent_speed.toFixed(2)} m/s` : ''}
          </dd>
          <dt>Simulation runs at</dt>
          <dd className="mono">{view ? `${view.real_time_factor.toFixed(2)}x` : ''}</dd>
        </dl>
      </section>

      <section className="panel eng-time" aria-label="State and speed over time">
        <canvas
          ref={timeRef}
          role="img"
          aria-label="Mission states over the last seconds, with the speed asked for and let through"
        />
      </section>
    </main>
  );
}
