// The bridge address a person types, and the ones they used before. A bare
// host is enough ("10.0.0.5", "robot.local:5800"): the scheme, the bridge's
// port and its path are filled in. Recent addresses live in localStorage, so
// reopening Studio does not mean retyping the robot's address.

export const BRIDGE_URLS_KEY = 'talos-studio-bridge-urls';
export const MAX_RECENT_URLS = 5;
const BRIDGE_PORT = '5800';
const BRIDGE_PATH = '/telemetry';

// Browsers disagree on what the URL parser refuses: Chromium percent-encodes
// "not a host!!" where Node throws. So the host is checked here.
const HOSTNAME = /^(?:[a-z\d](?:[a-z\d._-]*[a-z\d.])?|\[[\da-f:.]+\])$/i;

// The WebSocket URL `raw` names, or null when it does not name one.
export function normalizeBridgeUrl(raw: string): string|null {
  const text = raw.trim();
  // A bare number parses as an IPv4 address (1234 is 0.0.4.210), which is
  // never what was meant.
  if (!text || /^\d+$/.test(text) || /\s/.test(text)) return null;
  const hasScheme = /^[a-z][a-z\d+.-]*:\/\//i.test(text);
  let url: URL;
  try {
    url = new URL((hasScheme ? text : `ws://${text}`)
                      .replace(/^http(s?):\/\//i, 'ws$1://'));
  } catch {
    return null;
  }
  if (url.protocol !== 'ws:' && url.protocol !== 'wss:') return null;
  if (!HOSTNAME.test(url.hostname)) return null;
  if (!hasScheme && !url.port) url.port = BRIDGE_PORT;
  if (url.pathname === '/') url.pathname = BRIDGE_PATH;
  url.hash = '';  // the WebSocket constructor rejects a fragment
  return url.toString();
}

export function loadRecentUrls(): string[] {
  try {
    const parsed: unknown = JSON.parse(localStorage.getItem(BRIDGE_URLS_KEY) ?? '[]');
    if (!Array.isArray(parsed)) return [];
    return parsed
        .filter((u): u is string =>
            typeof u === 'string' && normalizeBridgeUrl(u) === u)
        .slice(0, MAX_RECENT_URLS);
  } catch {
    return [];  // storage blocked or not JSON: no history
  }
}

// Puts `url` first, without repeats, and returns the new list.
export function rememberUrl(url: string, recent: readonly string[]): string[] {
  const next = [url, ...recent.filter(u => u !== url)].slice(0, MAX_RECENT_URLS);
  try {
    localStorage.setItem(BRIDGE_URLS_KEY, JSON.stringify(next));
  } catch {
    // Storage blocked: remembered for this visit only.
  }
  return next;
}
