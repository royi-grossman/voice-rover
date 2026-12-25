import { usePanel } from '../panels';
import { where, type Thing } from './report';
import './found.css';

export function FoundThings({ things }: { things: Thing[] }) {
  const [open, setOpen] = usePanel('found');

  return (
    <>
      <button
        type="button"
        className="found-button"
        aria-expanded={open}
        onClick={() => setOpen(!open)}
      >
        Found
        {things.length > 0 && <span aria-label={`${things.length} things`}>{things.length}</span>}
      </button>
      {open && (
        <aside className="found-page" aria-label="Things found on the floor">
          <header>
            <h2>Found on the floor</h2>
            <button type="button" onClick={() => setOpen(false)}>
              Close
            </button>
          </header>
          {things.length === 0 ? (
            <p>Nothing new on the floor where the robot has looked.</p>
          ) : (
            [...things].reverse().map((t) => (
              <figure key={t.id}>
                {t.photo && <img src={`data:image/jpeg;base64,${t.photo}`} alt={where(t)} />}
                <figcaption>
                  <strong>{where(t)}</strong>
                  <small>{t.time.slice(11, 19)}</small>
                </figcaption>
              </figure>
            ))
          )}
        </aside>
      )}
    </>
  );
}
