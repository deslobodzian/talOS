// What this browser tab was watching, so a reload carries on watching it
// instead of asking for the source again. Kept in sessionStorage: a new tab
// still starts at the source chooser.

import {normalizeBridgeUrl} from './bridgeUrl';

export const RESUME_KEY = 'talos-studio-resume';
export type ResumeSource = {kind: 'demo'}|{kind: 'live'; url: string};
const DEMO = 'demo';

export function loadResume(): ResumeSource|null {
  try {
    const saved = sessionStorage.getItem(RESUME_KEY);
    if (saved === DEMO) return {kind: 'demo'};
    if (saved && normalizeBridgeUrl(saved) === saved) return {kind: 'live', url: saved};
  } catch {
    // Storage blocked: nothing to resume.
  }
  return null;
}

export function saveResume(source: ResumeSource|null) {
  try {
    if (source === null) sessionStorage.removeItem(RESUME_KEY);
    else sessionStorage.setItem(RESUME_KEY, source.kind === 'demo' ? DEMO : source.url);
  } catch {
    // Storage blocked: a reload starts at the source chooser.
  }
}
