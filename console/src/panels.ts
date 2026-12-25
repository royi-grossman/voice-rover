import { useSyncExternalStore } from 'react';
import { Store } from './model/store';
import './panels.css';

/** The pages opened from the header lie in one place, so only one of them is open at a time. */
const shown = new Store<{ name: string | null }>({ name: null });

export function usePanel(name: string): [boolean, (open: boolean) => void] {
  const open = useSyncExternalStore(shown.subscribe, () => shown.get().name === name);
  return [open, (next) => shown.set({ name: next ? name : null })];
}
