import { useEffect, useRef, useState } from 'react';
import type { Session } from '../model/session';

const STALE_MS = 2000;

const decode = (base64: string, format: string): Promise<ImageBitmap> => {
  const bytes = Uint8Array.from(atob(base64), (c) => c.charCodeAt(0));
  const type = format.includes('png') ? 'image/png' : 'image/jpeg';
  return createImageBitmap(new Blob([bytes], { type }));
};

export function CameraPanel({
  session,
  online,
  recorded = false,
}: {
  session: Session;
  online: boolean;
  /** The pictures come from a recording, not from the robot as it is now. */
  recorded?: boolean;
}) {
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const [info, setInfo] = useState<{ fps: number; size: string } | null>(null);

  useEffect(() => {
    let busy = false;
    let disposed = false;
    let frames = 0;
    let lastFrame = 0;
    let size = '';

    const off = session.onImage((image) => {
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
    };
  }, [session]);

  const live = online && info !== null;

  return (
    <section className="panel camera-panel" aria-label="Robot camera">
      <div className="panel-head">
        <h2>Camera</h2>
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
          aria-label="View from the robot's camera"
          data-testid="camera-canvas"
          className={live ? '' : 'stale'}
        />
        {!live && <p>Waiting for /camera/image_raw/compressed</p>}
      </div>
    </section>
  );
}
