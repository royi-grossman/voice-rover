import { useEffect, useRef, useState } from 'react';
import type { Session, View } from '../model/session';

const STALE_MS = 2000;

const VIEWS: Record<View, { name: string; label: string; topic: string }> = {
  robot: {
    name: 'Robot camera',
    label: "View from the robot's camera",
    topic: '/camera/image_raw/compressed',
  },
  chase: {
    name: 'Chase view',
    label: 'View from behind the robot',
    topic: '/film/chase_view/compressed',
  },
};

const decode = (base64: string, format: string): Promise<ImageBitmap> => {
  const bytes = Uint8Array.from(atob(base64), (c) => c.charCodeAt(0));
  const type = format.includes('png') ? 'image/png' : 'image/jpeg';
  return createImageBitmap(new Blob([bytes], { type }));
};

/** Whether this run has a chase camera. Its topic may appear at any time, and only frames tell. */
function useChaseView(session: Session, online: boolean): boolean {
  const [seen, setSeen] = useState(false);
  useEffect(() => {
    if (!online) return;
    const off = session.onImage('chase', () => {
      setSeen(true);
    });
    return () => {
      off();
      setSeen(false);
    };
  }, [session, online]);
  return seen;
}

export function CameraPanel({
  session,
  online,
  capture = false,
  recorded = false,
}: {
  session: Session;
  online: boolean;
  capture?: boolean;
  /** The pictures come from a recording, not from the robot as it is now. */
  recorded?: boolean;
}) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const [info, setInfo] = useState<{ fps: number; size: string } | null>(null);
  const [wanted, setWanted] = useState<View>('robot');
  const choice = useChaseView(session, online) && !capture;
  const view = choice ? wanted : 'robot';

  useEffect(() => {
    let busy = false;
    let disposed = false;
    let frames = 0;
    let lastFrame = 0;
    let size = '';

    const off = session.onImage(view, (image) => {
      // Frames that arrive while the last one is still decoding are dropped.
      if (busy) return;
      busy = true;
      decode(image.data, image.format)
        .then((bitmap) => {
          const canvas = canvasRef.current;
          if (disposed || !canvas) return;
          if (canvas.width !== bitmap.width || canvas.height !== bitmap.height) {
            canvas.width = bitmap.width;
            canvas.height = bitmap.height;
          }
          canvas.getContext('2d')!.drawImage(bitmap, 0, 0);
          size = `${bitmap.width}×${bitmap.height}`;
          bitmap.close();
          frames++;
          lastFrame = performance.now();
          setInfo((previous) => previous ?? { fps: 0, size });
        })
        .catch((error: unknown) => {
          console.warn('Could not decode camera frame', error);
        })
        .finally(() => {
          busy = false;
        });
    });

    const meter = setInterval(() => {
      const stale = performance.now() - lastFrame > STALE_MS;
      setInfo(stale ? null : { fps: frames, size });
      frames = 0;
    }, 1000);

    return () => {
      disposed = true;
      off();
      clearInterval(meter);
      setInfo(null);
    };
  }, [session, view]);

  const live = online && info !== null;

  return (
    <section className="panel camera-panel" aria-label="Robot camera">
      <div className="panel-head">
        <h2>Camera</h2>
        {choice && (
          <div className="camera-views" role="group" aria-label="Camera view">
            {(['robot', 'chase'] as const).map((option) => (
              <button
                key={option}
                type="button"
                aria-pressed={view === option}
                onClick={() => {
                  setWanted(option);
                }}
              >
                {VIEWS[option].name}
              </button>
            ))}
          </div>
        )}
        <span className="mono meta">
          {live ? `${info.size}${info.fps && !recorded ? ` · ${info.fps} fps` : ''}` : ''}
        </span>
        <span className={live && !recorded ? 'tag tag-live' : 'tag'}>
          {recorded ? 'Recorded' : live ? 'Live' : 'No signal'}
        </span>
      </div>
      <div className="camera-frame">
        <canvas
          ref={canvasRef}
          width={640}
          height={480}
          role="img"
          aria-label={VIEWS[view].label}
          data-testid="camera-canvas"
          className={live ? '' : 'stale'}
        />
        {!live && <p>Waiting for {VIEWS[view].topic}</p>}
      </div>
    </section>
  );
}
