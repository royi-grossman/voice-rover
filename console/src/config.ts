const STORAGE_KEY = 'voice-rover.rosbridge-url';

export interface Config {
  url: string;
  mock: boolean;
  capture: boolean;
}

export const isRosbridgeUrl = (value: string): boolean => /^wss?:\/\/[^\s/]+/.test(value);

/** Precedence: ?ws= in the address, the saved setting, the build default, then this host. */
export function readConfig(
  search: string,
  hostname: string,
  saved: string | null,
  buildDefault?: string,
): Config {
  const params = new URLSearchParams(search);
  const flag = (name: string) => params.has(name) && params.get(name) !== '0';
  const url = [params.get('ws'), saved, buildDefault].find(
    (candidate): candidate is string => !!candidate && isRosbridgeUrl(candidate),
  );
  return {
    url: url ?? `ws://${hostname || 'localhost'}:9090`,
    mock: flag('mock'),
    capture: flag('capture'),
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
    // Private browsing: the address still works through ?ws=.
  }
}
