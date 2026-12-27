const STORAGE_KEY = 'voice-rover.rosbridge-url';

export interface Config {
  url: string;
  mock: boolean;
  capture: boolean;
  /** Opens with the engineering view. */
  engineering: boolean;
  /** Opens with the arm's view instead of the map, if the robot has an arm. */
  arm: boolean;
}

export const isRosbridgeUrl = (value: string): boolean => /^wss?:\/\/[^\s/]+/.test(value);

/** A link must not send the console, microphone included, to somebody else's host. */
const isOnHost = (url: string, hostname: string): boolean => {
  try {
    return new URL(url).hostname === (hostname || 'localhost');
  } catch {
    return false;
  }
};

/**
 * Precedence: ?ws= in the address (this host only), the saved setting, the build default, then
 * this host.
 */
export function readConfig(
  search: string,
  hostname: string,
  saved: string | null,
  buildDefault?: string,
): Config {
  const params = new URLSearchParams(search);
  const flag = (name: string) => params.has(name) && params.get(name) !== '0';
  const linked = params.get('ws');
  const url = [linked && isOnHost(linked, hostname) ? linked : null, saved, buildDefault].find(
    (candidate): candidate is string => !!candidate && isRosbridgeUrl(candidate),
  );
  return {
    url: url ?? `ws://${hostname || 'localhost'}:9090`,
    mock: flag('mock'),
    capture: flag('capture'),
    engineering: flag('engineering'),
    arm: flag('arm'),
  };
}

export function savedUrl(): string | null {
  try {
    return localStorage.getItem(STORAGE_KEY);
  } catch {
    return null;
  }
}

export function saveUrl(url: string): void {
  try {
    localStorage.setItem(STORAGE_KEY, url);
  } catch {
    // Private browsing: the address is not remembered.
  }
}
