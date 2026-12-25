import { missionState } from '../model/format';
import type { Session, UiState } from '../model/session';
import { MissionState, PlaceSource } from '../ros/types';

export function MissionPanel({
  session,
  ui,
  capture,
}: {
  session: Session;
  ui: UiState;
  capture: boolean;
}) {
  const { mission, places, connection } = ui;
  const online = connection.state === 'open';
  const state = mission ? missionState(mission.state) : null;
  // Also while paused: then it goes on following.
  const following = mission !== null && mission.person > 0;
  const moving =
    mission !== null &&
    !following &&
    (mission.state === MissionState.NAVIGATING || mission.state === MissionState.PAUSED) &&
    mission.distanceTotal > 0;
  const exploring = mission?.state === MissionState.EXPLORING;
  const destination = mission?.place
    ? mission.place
    : following
      ? 'A person'
      : exploring
        ? 'Whole building'
        : 'No destination';
  const progress = moving
    ? Math.min(1, Math.max(0, 1 - mission.distanceRemaining / mission.distanceTotal))
    : 0;

  return (
    <section className="panel mission-panel" aria-label="Mission">
      <div
        className="progress"
        role="progressbar"
        aria-label="Progress to destination"
        aria-valuemin={0}
        aria-valuemax={100}
        aria-valuenow={Math.round(progress * 100)}
      >
        <span style={{ width: `${progress * 100}%` }} />
      </div>
      <div className="mission-state">
        <span
          className={`state tone-${online && state ? state.tone : 'neutral'}`}
          data-testid="mission-state"
        >
          {state && !online && 'Last known: '}
          {state?.label ?? 'No status'}
        </span>
        <p className="destination" data-testid="mission-place">
          {destination}
        </p>
        {mission !== null && mission.remaining.length > 0 && (
          <p className="stops" data-testid="mission-stops">
            Then {mission.remaining.join(', ')}
          </p>
        )}
        <p className="detail">{mission?.detail ?? 'Waiting for /mission/status'}</p>
      </div>
      <div className="distance">
        {exploring && ui.map ? (
          <>
            <p className="distance-value mono">
              {ui.map.knownArea.toFixed(0)}
              <small>m²</small>
            </p>
            <p className="distance-label">mapped</p>
          </>
        ) : (
          <>
            <p className="distance-value mono" data-testid="distance">
              {moving || following ? mission.distanceRemaining.toFixed(1) : '–'}
              <small>m</small>
            </p>
            <p className="distance-label">{following ? 'to the person' : 'remaining'}</p>
          </>
        )}
      </div>
      <div className="places">
        <h3>Known places</h3>
        <ul data-testid="places">
          {places.length === 0 && <li className="hint">None yet</li>}
          {places.map((place) => {
            const source = place.source === PlaceSource.TAG ? 'sign' : 'saved';
            return (
              <li key={place.name}>
                {capture ? (
                  <span className="chip">{place.name}</span>
                ) : (
                  <button
                    type="button"
                    className="chip"
                    disabled={!online}
                    title={`Send the robot to ${place.name} (${source})`}
                    onClick={() => session.sendText(`go to ${place.name}`)}
                  >
                    {place.name}
                  </button>
                )}
              </li>
            );
          })}
        </ul>
      </div>
    </section>
  );
}
