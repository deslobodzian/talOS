// Official top-down FRC season field catalog and dimension helpers shared
// across Studio SPAs (MIT-licensed assets from `//frc/fields:images`, bundled
// offline under `./fields/<year>.png`).
//
// Imported statically from the single source of truth `frc/fields/catalog.json`
// and inlined by Vite at build time (zero runtime fetch); field lengths and
// widths derive directly from `width_px / pixels_per_m - 2 * margin_m`.

import fieldCatalog from '../../frc/fields/catalog.json';

export type AllianceFlip = 'rotate' | 'mirror';

export interface FieldDimensions {
  length_m: number;
  width_m: number;
}

export interface CatalogFieldEntry {
  year: number;
  file: string;
  width_px: number;
  height_px: number;
  pixels_per_m: number;
  margin_m: number;
  alliance_flip?: AllianceFlip;
}

export interface FrcFieldPreset {
  year: number;
  label: string;
  url: string;
  width_px: number;
  height_px: number;
  pixels_per_m: number;
  margin_m: number;
}

const DEFAULT_FALLBACK_FRC_YEAR = 2026;
const AUTO_MATCH_TOLERANCE_M = 0.25;
const MATCH_TIE_EPSILON_M = 1e-4;
const MARGIN_SIDES_PER_AXIS = 2;

export function buildFrcFieldPresets(
  baseUrl = './fields',
): readonly FrcFieldPreset[] {
  const cleanBase = baseUrl.replace(/\/$/, '');
  return (fieldCatalog.fields as readonly CatalogFieldEntry[]).map(entry => ({
    year: entry.year,
    label: `FRC ${entry.year}`,
    url: `${cleanBase}/${entry.file}`,
    width_px: entry.width_px,
    height_px: entry.height_px,
    pixels_per_m: entry.pixels_per_m,
    margin_m: entry.margin_m,
  }));
}

export const FRC_FIELD_PRESETS: readonly FrcFieldPreset[] =
  buildFrcFieldPresets();

export const DEFAULT_FRC_YEAR =
  FRC_FIELD_PRESETS[0]?.year ?? DEFAULT_FALLBACK_FRC_YEAR;

export function fieldPresetDimensionsM(preset: FrcFieldPreset): FieldDimensions {
  if (
    !Number.isFinite(preset.width_px) ||
    !Number.isFinite(preset.height_px) ||
    !Number.isFinite(preset.pixels_per_m) ||
    !Number.isFinite(preset.margin_m) ||
    preset.pixels_per_m <= 0
  ) {
    throw new RangeError('FRC field preset contains non-finite or non-positive geometry');
  }
  return {
    length_m:
      preset.width_px / preset.pixels_per_m -
      MARGIN_SIDES_PER_AXIS * preset.margin_m,
    width_m:
      preset.height_px / preset.pixels_per_m -
      MARGIN_SIDES_PER_AXIS * preset.margin_m,
  };
}

export function getFrcFieldPreset(year: number): FrcFieldPreset | null {
  return FRC_FIELD_PRESETS.find(p => p.year === year) ?? null;
}

// Selects the closest FRC season field preset whose inner perimeter matches
// `field` within tolerance (preferring the newest season on ties), falling
// back to `DEFAULT_FRC_YEAR` when the workspace uses standard or non-finite
// dimensions.
export function selectMatchingFrcYear(field: FieldDimensions): number {
  if (!Number.isFinite(field.length_m) || !Number.isFinite(field.width_m)) {
    return DEFAULT_FRC_YEAR;
  }
  let bestYear: number | null = null;
  let bestErr = Infinity;
  for (const preset of FRC_FIELD_PRESETS) {
    const dims = fieldPresetDimensionsM(preset);
    const err = Math.hypot(
      dims.length_m - field.length_m,
      dims.width_m - field.width_m,
    );
    if (err <= AUTO_MATCH_TOLERANCE_M && err < bestErr - MATCH_TIE_EPSILON_M) {
      bestErr = err;
      bestYear = preset.year;
    }
  }
  return bestYear ?? DEFAULT_FRC_YEAR;
}
