import { useCallback, useEffect, useRef, useState, type KeyboardEvent } from 'react';
import type { Config } from '../config';
import type { Session, UiState } from '../model/session';
import {
  fitBounds,
  pan,
  screenToWorld,
  zoomAt,
  type Point,
  type Size,
  type View,
} from '../model/view';
import { HEAT_LEGEND } from '../heatmap/paint';
import { ZoneControls } from '../zones/ZoneControls';
import type { Draft, ZoneKind } from '../zones/zones';
import { FitIcon, FollowIcon, MinusIcon, PlusIcon } from './icons';
import { MAP_COLOURS, MapPainter } from './mapRender';

/** fit: keep the whole known map visible as it grows. follow: centre on the robot. */
type Mode = 'fit' | 'follow' | 'free';

interface Camera {
  mode: Mode;
  view: View;
  dirty: boolean;
}

const LEGEND = [
  ['Robot', MAP_COLOURS.robot],
  ['Planned path', MAP_COLOURS.path],
  ['Travelled', MAP_COLOURS.trail],
  ['Lidar', MAP_COLOURS.scan],
  ['Place', MAP_COLOURS.place],
  ['Person', MAP_COLOURS.person],
] as const;

export function MapPanel({
  session,
  ui,
  config,
  title = 'Live map',
}: {
  session: Session;
  ui: UiState;
  config: Config;
  title?: string;
}) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const poseRef = useRef<HTMLSpanElement>(null);
  const camera = useRef<Camera>({ mode: 'fit', view: { cx: 0, cy: 0, scale: 40 }, dirty: true });
  const size = useRef<Size>({ width: 1, height: 1 });
  const [mode, setMode] = useState<Mode>('fit');
  const heat = useRef(false);
  const [showHeat, setShowHeat] = useState(false);
  const toggleHeat = () => {
    heat.current = !heat.current;
    camera.current.dirty = true;
    setShowHeat(heat.current);
  };
  // While a kind of zone is chosen, dragging draws one instead of moving the map.
  const drawing = useRef<ZoneKind | null>(null);
  const draft = useRef<Draft | null>(null);
  const [zoneKind, setZoneKind] = useState<ZoneKind | null>(null);
  const chooseZone = useCallback((kind: ZoneKind | null) => {
    drawing.current = kind;
    draft.current = null;
    camera.current.dirty = true;
    setZoneKind(kind);
  }, []);

  const change = useCallback((next: Mode, view?: View) => {
    camera.current = { mode: next, view: view ?? camera.current.view, dirty: true };
    setMode(next);
  }, []);
  const zoom = useCallback(
    (factor: number, anchor?: Point) => {
      const s = size.current;
      const { view, mode: current } = camera.current;
      // Zooming while following keeps the robot centred.
      const centre = { x: s.width / 2, y: s.height / 2 };
      const at = current === 'follow' ? centre : (anchor ?? centre);
      change(current === 'follow' ? 'follow' : 'free', zoomAt(view, s, at, factor));
    },
    [change],
  );

  useEffect(() => {
    const canvas = canvasRef.current!;
    const ctx = canvas.getContext('2d', { alpha: false })!;
    const painter = new MapPainter();
    let drawn = -1;
    let frame = 0;

    const resize = new ResizeObserver(() => {
      const { width, height } = canvas.getBoundingClientRect();
      const ratio = window.devicePixelRatio || 1;
      size.current = { width, height };
      canvas.width = Math.max(1, Math.round(width * ratio));
      canvas.height = Math.max(1, Math.round(height * ratio));
      ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
      camera.current.dirty = true;
    });
    resize.observe(canvas);

    const render = () => {
      frame = requestAnimationFrame(render);
      const { world } = session;
      const cam = camera.current;
      if (!cam.dirty && drawn === world.version) return;
      cam.dirty = false;
      drawn = world.version;

      const robot = world.robot();
      if (cam.mode === 'fit' && world.known) {
        // Leave room above and below for the overlaid title, controls and legend.
        const padding = size.current.width < 600 ? { x: 22, y: 60 } : { x: 28, y: 70 };
        cam.view = fitBounds(world.known, size.current, padding);
      } else if (cam.mode === 'follow' && robot) {
        cam.view = { ...cam.view, cx: robot.x, cy: robot.y };
      }
      painter.showHeat = heat.current;
      painter.draft = draft.current;
      painter.draw(ctx, size.current, cam.view, world, session.ui.get().mission);
      if (poseRef.current) {
        poseRef.current.textContent = robot
          ? `x ${robot.x.toFixed(2)}  y ${robot.y.toFixed(2)}  hdg ${Math.round(
              (((robot.yaw * 180) / Math.PI + 360) % 360) % 360,
            )}°`
          : 'pose unavailable';
      }
    };
    render();

    // Pointer pan and pinch zoom.
    const pointers = new Map<number, Point>();
    const local = (e: { clientX: number; clientY: number }): Point => {
      const box = canvas.getBoundingClientRect();
      return { x: e.clientX - box.left, y: e.clientY - box.top };
    };
    const down = (e: PointerEvent) => {
      canvas.setPointerCapture(e.pointerId);
      pointers.set(e.pointerId, local(e));
      if (drawing.current && pointers.size === 1) {
        // Hold the view still, or the corners would move under the pointer.
        if (camera.current.mode !== 'free') change('free');
        const at = screenToWorld(camera.current.view, size.current, local(e));
        draft.current = { kind: drawing.current, from: at, to: at };
      } else draft.current = null;
    };
    const move = (e: PointerEvent) => {
      const previous = pointers.get(e.pointerId);
      if (!previous) return;
      const next = local(e);
      const other = [...pointers].find(([id]) => id !== e.pointerId)?.[1];
      pointers.set(e.pointerId, next);
      if (draft.current && !other) {
        const to = screenToWorld(camera.current.view, size.current, next);
        draft.current = { ...draft.current, to };
        camera.current.dirty = true;
        return;
      }
      if (other) {
        const before = Math.hypot(previous.x - other.x, previous.y - other.y);
        const after = Math.hypot(next.x - other.x, next.y - other.y);
        if (before > 0) {
          zoom(after / before, {
            x: (next.x + other.x) / 2,
            y: (next.y + other.y) / 2,
          });
        }
      } else if (next.x !== previous.x || next.y !== previous.y) {
        change('free', pan(camera.current.view, next.x - previous.x, next.y - previous.y));
      }
    };
    const up = (e: PointerEvent) => {
      pointers.delete(e.pointerId);
      const done = draft.current;
      draft.current = null;
      camera.current.dirty = true;
      if (done && e.type === 'pointerup') {
        session.addZone(done.kind, done.from, done.to);
        chooseZone(null);
      }
    };
    const wheel = (e: WheelEvent) => {
      e.preventDefault();
      zoom(Math.exp(-e.deltaY * 0.0015), local(e));
    };
    canvas.addEventListener('pointerdown', down);
    canvas.addEventListener('pointermove', move);
    canvas.addEventListener('pointerup', up);
    canvas.addEventListener('pointercancel', up);
    canvas.addEventListener('wheel', wheel, { passive: false });
    return () => {
      cancelAnimationFrame(frame);
      resize.disconnect();
      canvas.removeEventListener('pointerdown', down);
      canvas.removeEventListener('pointermove', move);
      canvas.removeEventListener('pointerup', up);
      canvas.removeEventListener('pointercancel', up);
      canvas.removeEventListener('wheel', wheel);
    };
  }, [session, change, zoom, chooseZone]);

  const onKeyDown = (event: KeyboardEvent) => {
    const step: Record<string, [number, number]> = {
      ArrowLeft: [60, 0],
      ArrowRight: [-60, 0],
      ArrowUp: [0, 60],
      ArrowDown: [0, -60],
    };
    const arrow = step[event.key];
    if (arrow) change('free', pan(camera.current.view, ...arrow));
    else if (event.key === '+' || event.key === '=') zoom(1.25);
    else if (event.key === '-') zoom(0.8);
    else if (event.key === 'f') change('follow');
    else if (event.key === '0') change('fit');
    else return;
    event.preventDefault();
  };

  const offline = ui.connection.state !== 'open';
  const silent = ui.connection.state === 'silent';

  return (
    <section className="panel map-panel" aria-label="Map">
      <canvas
        ref={canvasRef}
        tabIndex={0}
        role="application"
        aria-label="Live map. Arrow keys pan, plus and minus zoom, F follows the robot, 0 fits the map."
        onKeyDown={onKeyDown}
        data-testid="map-canvas"
      />

      <div className="overlay top-left">
        <h2>{title}</h2>
        {ui.map ? (
          <p className="mono" data-testid="map-stats">
            {ui.map.knownArea.toFixed(0)} m² mapped · {Math.round(ui.map.resolution * 100)} cm cells
          </p>
        ) : (
          <p>Waiting for /map</p>
        )}
      </div>

      {!config.capture && (
        <div className="overlay top-right view-controls" role="group" aria-label="Map view">
          <button
            type="button"
            aria-label="Fit the map"
            aria-pressed={mode === 'fit'}
            onClick={() => change('fit')}
          >
            <FitIcon />
            <span>Fit</span>
          </button>
          <button
            type="button"
            aria-label="Follow the robot"
            aria-pressed={mode === 'follow'}
            onClick={() => change('follow')}
          >
            <FollowIcon />
            <span>Follow</span>
          </button>
          <button type="button" aria-label="Heat map" aria-pressed={showHeat} onClick={toggleHeat}>
            Heat
          </button>
          <button type="button" aria-label="Zoom in" onClick={() => zoom(1.3)}>
            <PlusIcon />
          </button>
          <button type="button" aria-label="Zoom out" onClick={() => zoom(1 / 1.3)}>
            <MinusIcon />
          </button>
        </div>
      )}

      {!config.capture && (
        <ZoneControls
          drawing={zoneKind}
          online={ui.connection.state === 'open'}
          onChoose={chooseZone}
          onClear={() => {
            chooseZone(null);
            session.clearZones();
          }}
        />
      )}

      <div className="overlay bottom-right legend">
        <ul>
          {[...LEGEND, ...(showHeat ? HEAT_LEGEND : [])].map(([label, colour]) => (
            <li key={label}>
              <span className="swatch" style={{ background: colour }} />
              {label}
            </li>
          ))}
        </ul>
        <span className="mono pose" ref={poseRef} />
      </div>

      {offline && (
        <div className="veil" role="alert">
          <strong>
            {silent
              ? 'No data from the robot'
              : ui.map
                ? 'Connection lost'
                : 'Waiting for the robot'}
          </strong>
          {silent ? (
            <p>
              Nothing has arrived from <span className="mono">{config.url}</span> for some seconds.
              What you see is out of date.
            </p>
          ) : (
            <p>
              Trying <span className="mono">{config.url}</span>. Start the simulation with{' '}
              <span className="mono">docker compose --profile sim up</span>, or open{' '}
              <a href="?mock=1">the simulated demo</a>.
            </p>
          )}
        </div>
      )}
    </section>
  );
}
