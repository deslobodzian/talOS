// Official top-down FRC season field images (MIT-licensed assets from
// `//frc/fields:images`, bundled offline under `./fields/<year>.png`).
// Imported statically from the single source of truth `frc/fields/catalog.json`
// and inlined by Vite at build time (zero runtime fetch); field lengths and
// widths derive directly from `width_px / pixels_per_m - 2 * margin_m`.

import fieldCatalog from '../../../../frc/fields/catalog.json';
import type {FieldDimensions, FrcFieldPreset} from './types';

interface CatalogFieldEntry {
  year: number;
  file: string;
  width_px: number;
  height_px: number;
  pixels_per_m: number;
  margin_m: number;
}

export const FRC_FIELD_PRESETS: readonly FrcFieldPreset[] = (
  fieldCatalog.fields as readonly CatalogFieldEntry[]
).map(entry => ({
  year: entry.year,
  label: `FRC ${entry.year}`,
  url: `./fields/${entry.file}`,
  width_px: entry.width_px,
  height_px: entry.height_px,
  pixels_per_m: entry.pixels_per_m,
  margin_m: entry.margin_m,
}));

export const DEFAULT_FRC_YEAR = FRC_FIELD_PRESETS[0]?.year ?? 2026;
const AUTO_MATCH_TOLERANCE_M = 0.25;

export function fieldPresetDimensionsM(preset: FrcFieldPreset): FieldDimensions {
  return {
    length_m: preset.width_px / preset.pixels_per_m - 2 * preset.margin_m,
    width_m: preset.height_px / preset.pixels_per_m - 2 * preset.margin_m,
  };
}

export function getFrcFieldPreset(year: number): FrcFieldPreset | null {
  return FRC_FIELD_PRESETS.find(p => p.year === year) ?? null;
}

// Selects the closest FRC season field preset whose inner perimeter matches
// `field` within tolerance (preferring the newest season on ties), falling
// back to `DEFAULT_FRC_YEAR` when the workspace uses standard dimensions.
export function selectMatchingFrcYear(field: FieldDimensions): number {
  let bestYear: number | null = null;
  let bestErr = Infinity;
  for (const preset of FRC_FIELD_PRESETS) {
    const dims = fieldPresetDimensionsM(preset);
    const err = Math.hypot(
      dims.length_m - field.length_m,
      dims.width_m - field.width_m,
    );
    if (err <= AUTO_MATCH_TOLERANCE_M && err < bestErr - 1e-4) {
      bestErr = err;
      bestYear = preset.year;
    }
  }
  return bestYear ?? DEFAULT_FRC_YEAR;
}
