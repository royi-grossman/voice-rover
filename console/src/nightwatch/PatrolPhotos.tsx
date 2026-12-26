import { usePanel } from '../panels';
import type { PlaceVisit } from '../ros/types';
import { summary, timeOf } from './report';
import './photos.css';

export function PatrolPhotos({ visits }: { visits: PlaceVisit[] }) {
  const [open, setOpen] = usePanel('photos');
  const changed = visits.filter((v) => v.appeared.length + v.gone.length > 0).length;

  return (
    <>
      <button
        type="button"
        className="photos-button"
        aria-expanded={open}
        onClick={() => setOpen(!open)}
      >
        Photos
        {changed > 0 && <span aria-label={`${changed} places changed`}>{changed}</span>}
      </button>
      {open && (
        <aside className="photos-page" aria-label="Patrol photos">
          <header>
            <h2>Patrol photos</h2>
            <button type="button" onClick={() => setOpen(false)}>
              Close
            </button>
          </header>
          {visits.length === 0 ? (
            <p>No photos yet. The robot takes one each time it arrives at a place.</p>
          ) : (
            visits.map((v) => (
              <figure key={v.place}>
                <img
                  src={`data:image/jpeg;base64,${v.photo.data}`}
                  alt={`${v.place}: ${summary(v)}`}
                />
                <figcaption>
                  <strong>{v.place}</strong>
                  <span className={v.appeared.length + v.gone.length > 0 ? 'changed' : ''}>
                    {summary(v)}
                  </span>
                  <small>
                    visit {v.visit}, {timeOf(v)}
                  </small>
                </figcaption>
              </figure>
            ))
          )}
        </aside>
      )}
    </>
  );
}
