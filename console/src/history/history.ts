export interface Mission {
  id: number;
  /** Seconds since 1970. */
  started: number;
  seconds: number;
  metres: number;
  /** Empty when the robot started on its own, for example to charge. */
  command: string;
  places: string[];
  outcome: string;
  route: [number, number][];
}

export interface History {
  missions: Mission[];
  commands: { at: number; text: string }[];
}

export function parseHistory(text: string): History | null {
  try {
    const value = JSON.parse(text) as Partial<History> | null;
    if (!Array.isArray(value?.missions) || !Array.isArray(value.commands)) return null;
    return { missions: value.missions, commands: value.commands };
  } catch {
    return null;
  }
}

export const duration = (seconds: number): string => {
  const whole = Math.round(seconds);
  return whole < 60 ? `${whole} s` : `${Math.floor(whole / 60)} min ${whole % 60} s`;
};

export const clock = (at: number): string =>
  new Date(at * 1000).toLocaleString([], {
    month: 'short',
    day: 'numeric',
    hour: '2-digit',
    minute: '2-digit',
  });
