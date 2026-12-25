import type { ZoneKind } from './zones';
import './zones.css';

export function ZoneControls({
  drawing,
  online,
  onChoose,
  onClear,
}: {
  drawing: ZoneKind | null;
  online: boolean;
  onChoose: (kind: ZoneKind | null) => void;
  onClear: () => void;
}) {
  const button = (kind: ZoneKind, label: string) => (
    <button
      type="button"
      className={kind}
      aria-pressed={drawing === kind}
      disabled={!online}
      onClick={() => onChoose(drawing === kind ? null : kind)}
    >
      {label}
    </button>
  );
  return (
    <div className="overlay zone-controls" role="group" aria-label="Zones">
      {button('keepout', 'Keep out')}
      {button('slow', 'Slow')}
      <button type="button" disabled={!online} onClick={onClear}>
        Clear zones
      </button>
      {drawing && <p role="status">Drag a rectangle on the map</p>}
    </div>
  );
}
