import { useState, useSyncExternalStore, type ReactNode } from 'react';
import './panels.css';

// The same width as in panels.css.
const narrow = (): MediaQueryList => window.matchMedia('(max-width: 1199px)');
const watch = (changed: () => void) => {
  const query = narrow();
  query.addEventListener('change', changed);
  return () => query.removeEventListener('change', changed);
};

/** The buttons of the header's pages: side by side on a desktop, else behind one button. */
export function PagesMenu({ children }: { children: ReactNode }) {
  const [open, setOpen] = useState(false);
  const small = useSyncExternalStore(watch, () => narrow().matches);
  return (
    <div className={open ? 'pages open' : 'pages'}>
      {small && (
        <button
          type="button"
          className="pages-toggle"
          aria-expanded={open}
          onClick={() => setOpen(!open)}
        >
          Pages
        </button>
      )}
      <div className="pages-list" onClick={() => setOpen(false)}>
        {children}
      </div>
    </div>
  );
}
