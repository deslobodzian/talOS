// Copies text and reports whether it was copied. navigator.clipboard exists
// only in a secure context, and a robot serves Studio over plain http, so the
// selection-based copy is the usual path there rather than a rare fallback.
export async function copyText(text: string): Promise<boolean> {
  if (typeof navigator !== 'undefined' && navigator.clipboard?.writeText) {
    try {
      await navigator.clipboard.writeText(text);
      return true;
    } catch {
      // Permission refused: the selection copy may still be allowed.
    }
  }
  if (typeof document === 'undefined' || typeof document.execCommand !== 'function')
    return false;
  const previous = document.activeElement as HTMLElement|null;
  const area = document.createElement('textarea');
  area.value = text;
  area.setAttribute('readonly', '');
  area.style.position = 'fixed';
  area.style.opacity = '0';
  document.body.appendChild(area);
  try {
    area.select();
    return document.execCommand('copy');
  } catch {
    return false;
  } finally {
    area.remove();
    previous?.focus?.({preventScroll: true});
  }
}
