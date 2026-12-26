export interface Check {
  name: string;
  level: number;
  message: string;
}

/** A part of the robot: as bad as the worst of its checks. */
export interface Part {
  name: string;
  level: number;
  checks: Check[];
}

export interface Health {
  /** Of the whole robot. */
  level: number;
  parts: Part[];
  /** ms, when it was reported. */
  at: number;
}

/** A report comes every second. An older one says nothing about now. */
export const STALE_MS = 6000;
export const STALE = 3;

/** The names on /diagnostics_agg are paths: /Rover, /Rover/Sensors, /Rover/Sensors/Lidar. */
export function parseHealth(
  status: { level: number; name: string; message: string }[],
  at: number,
): Health {
  let level = STALE;
  const parts = new Map<string, Part>();
  for (const s of status) {
    const [, , name, ...rest] = s.name.split('/');
    if (name === undefined) {
      level = s.level;
      continue;
    }
    const part = parts.get(name) ?? { name, level: STALE, checks: [] };
    parts.set(name, part);
    if (rest.length) part.checks.push({ name: rest.join('/'), level: s.level, message: s.message });
    else part.level = s.level;
  }
  return { level, parts: [...parts.values()], at };
}

export const isOld = (health: Health, now: number): boolean => now - health.at > STALE_MS;
