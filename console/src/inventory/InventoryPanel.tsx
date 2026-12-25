import { usePanel } from '../panels';
import { toCsv, type Item } from './inventory';
import './inventory.css';

function download(items: Item[]): void {
  const url = URL.createObjectURL(new Blob([toCsv(items)], { type: 'text/csv' }));
  const link = document.createElement('a');
  link.href = url;
  link.download = 'inventory.csv';
  link.click();
  URL.revokeObjectURL(url);
}

export function InventoryPanel({ items }: { items: Item[] }) {
  const [open, setOpen] = usePanel('inventory');
  return (
    <>
      <button
        type="button"
        className="inventory-button"
        aria-expanded={open}
        onClick={() => setOpen(!open)}
      >
        Stock
      </button>
      {open && (
        <aside className="inventory-page" aria-label="Inventory">
          <header>
            <h2>Inventory</h2>
            <button type="button" disabled={!items.length} onClick={() => download(items)}>
              Export CSV
            </button>
            <button type="button" onClick={() => setOpen(false)}>
              Close
            </button>
          </header>
          {!items.length ? (
            <p>No labels read yet. Let the robot explore or patrol.</p>
          ) : (
            <table>
              <thead>
                <tr>
                  <th>Item</th>
                  <th>Where</th>
                  <th>Map x, y</th>
                </tr>
              </thead>
              <tbody>
                {items.map((item) => (
                  <tr key={item.name}>
                    <td>{item.name}</td>
                    <td>{item.where || 'no place known'}</td>
                    <td className="mono">
                      {item.x.toFixed(1)}, {item.y.toFixed(1)}
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          )}
        </aside>
      )}
    </>
  );
}
