import { useRef, useState, type KeyboardEvent, type PointerEvent } from 'react';
import type { Session } from '../model/session';
import { clampSpot, freeSpot, wrapTurn, type Spot } from '../model/table';
import type { BoxSpot, BoxSpots } from '../ros/types';

const COLOURS: Record<string, string> = {
  'red box': '#d9534a',
  'blue box': '#4a7fe0',
  'green box': '#3fa866',
};
const STEP = 0.02; // m, with the arrow keys
const TURN = Math.PI / 12;

interface Drag extends Spot {
  item: string;
}

/**
 * The pick-up table from above, seen by somebody who faces it: drag a box, and the simulator puts
 * it there. The robot is not told; it has to find the box with its camera.
 */
export function TablePanel({
  session,
  table,
  onClose,
}: {
  session: Session;
  table: BoxSpots;
  onClose: () => void;
}) {
  const svgRef = useRef<SVGSVGElement>(null);
  const [drag, setDrag] = useState<Drag | null>(null);
  const [chosen, setChosen] = useState<string | null>(null);
  const { width, depth, box_size: size } = table;
  const box = table.boxes.find(({ item }) => item === chosen);

  const put = (spot: BoxSpot, to: Partial<BoxSpot>) => {
    const next = { ...spot, ...to };
    session.placeBox({
      item: spot.item,
      ...clampSpot(table, next),
      turn: wrapTurn(next.turn),
    });
  };
  /** Metres on the table under the pointer. */
  const under = (event: PointerEvent): Spot => {
    const at = new DOMPoint(event.clientX, event.clientY).matrixTransform(
      svgRef.current!.getScreenCTM()!.inverse(),
    );
    return clampSpot(table, { along: at.x, inset: -at.y });
  };
  const onKeyDown = (event: KeyboardEvent, spot: BoxSpot) => {
    const moves: Record<string, Partial<BoxSpot>> = {
      ArrowLeft: { along: spot.along - STEP },
      ArrowRight: { along: spot.along + STEP },
      ArrowUp: { inset: spot.inset + STEP / 2 },
      ArrowDown: { inset: spot.inset - STEP / 2 },
      r: { turn: spot.turn + TURN },
    };
    const move = moves[event.key];
    if (!move || event.repeat) return;
    event.preventDefault();
    put(spot, move);
  };

  const away = table.boxes.filter(({ on_table }) => !on_table);
  return (
    <section className="panel table-panel" aria-label="Pick-up table">
      <div className="panel-head">
        <h2>Pick-up table</h2>
        <button type="button" className="button" onClick={onClose}>
          Close
        </button>
      </div>
      <svg
        ref={svgRef}
        viewBox={`${-width / 2 - 0.02} ${-depth - 0.02} ${width + 0.04} ${depth + 0.09}`}
        data-testid="table"
      >
        <rect
          className="table-top"
          x={-width / 2}
          y={-depth}
          width={width}
          height={depth}
          rx={0.01}
        />
        <rect
          className="table-reach"
          x={-table.along_max - size / 2}
          y={-table.inset_max - size / 2}
          width={2 * table.along_max + size}
          height={table.inset_max - table.inset_min + size}
          rx={0.012}
        />
        <text className="table-side" x={0} y={0.045}>
          the robot comes from this side
        </text>
        {table.boxes
          .filter(({ on_table }) => on_table)
          .map((spot) => {
            const at = drag?.item === spot.item ? drag : spot;
            return (
              <g
                key={spot.item}
                role="button"
                tabIndex={0}
                aria-label={`${spot.item}, ${Math.round(spot.along * 100)} cm right of the middle. Arrow keys move it, R turns it.`}
                aria-pressed={chosen === spot.item}
                className="table-box"
                transform={`translate(${at.along} ${-at.inset}) rotate(${(-spot.turn * 180) / Math.PI})`}
                onFocus={() => {
                  setChosen(spot.item);
                }}
                onKeyDown={(event) => {
                  onKeyDown(event, spot);
                }}
                onPointerDown={(event) => {
                  event.currentTarget.setPointerCapture(event.pointerId);
                  setChosen(spot.item);
                  setDrag({ item: spot.item, along: spot.along, inset: spot.inset });
                }}
                onPointerMove={(event) => {
                  if (drag?.item === spot.item) setDrag({ item: spot.item, ...under(event) });
                }}
                onPointerUp={() => {
                  if (drag && (drag.along !== spot.along || drag.inset !== spot.inset)) {
                    put(spot, { along: drag.along, inset: drag.inset });
                  }
                  setDrag(null);
                }}
                onPointerCancel={() => {
                  setDrag(null);
                }}
              >
                <rect
                  x={-size / 2}
                  y={-size / 2}
                  width={size}
                  height={size}
                  rx={0.008}
                  fill={COLOURS[spot.item] ?? '#98a6b6'}
                />
              </g>
            );
          })}
      </svg>
      <div className="table-actions">
        <button
          type="button"
          className="button"
          disabled={!box?.on_table}
          onClick={() => {
            if (box) put(box, { turn: box.turn + TURN });
          }}
        >
          Turn {box?.on_table ? `the ${box.item}` : 'a box'}
        </button>
        {away.map((spot) => (
          <button
            key={spot.item}
            type="button"
            className="button"
            onClick={() => {
              put(spot, { ...freeSpot(table), turn: 0 });
            }}
          >
            Fetch the {spot.item}
          </button>
        ))}
      </div>
      <p className={table.refused ? 'table-note refused' : 'table-note'} role="status">
        {table.refused ||
          'Drag a box. Only the simulator hears where you put it: the robot has to look.'}
      </p>
    </section>
  );
}
