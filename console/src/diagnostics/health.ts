export interface Check {
  name: string;
  level: number;
  message: string;
  /** ms, when it was last reported. */
  at: number;
}

/** A check that has not been reported for this long says nothing about now. */
export const STALE_MS = 6000;
export const STALE = 3;

/** Several publishers share /diagnostics, so each message updates only what it names. */
export function mergeHealth(
  checks: Check[],
  status: { level: number; name: string; message: string }[],
  now: number,
): Check[] {
  const byName = new Map(checks.map((c) => [c.name, c]));
  for (const { name, level, message } of status) {
    // diagnostic_updater puts the node's name in front: "diagnostics: Lidar".
    const short = name.replace(/^diagnostics: /, '');
    byName.set(short, { name: short, level, message, at: now });
  }
  return [...byName.values()].sort((a, b) => a.name.localeCompare(b.name));
}

export const aged = (checks: Check[], now: number): Check[] =>
  checks.map((c) => (now - c.at > STALE_MS ? { ...c, level: STALE, message: 'no report' } : c));
