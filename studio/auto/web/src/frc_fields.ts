// Official top-down FRC season field images (MIT-licensed assets from
// `//frc/fields:images`, bundled offline under `./fields/<year>.png`).
// Single pixel-scale catalog matching `frc/fields/catalog.json`; field lengths
// and widths derive directly from `width_px / pixels_per_m - 2 * margin_m`.

import type {FieldDimensions, FrcFieldPreset} from './types';

export const FRC_FIELD_PRESETS: readonly FrcFieldPreset[] = [
  {
    year: 2026,
    label: 'FRC 2026',
    url: './fields/2026.png',
    width_px: 3508,
    height_px: 1814,
    pixels_per_m: 200.0,
    margin_m: 0.5,
  },
  {
    year: 2025,
    label: 'FRC 2025',
    url: './fields/2025.png',
    width_px: 3510,
    height_px: 1610,
    pixels_per_m: 200.0,
    margin_m: 0.0,
  },
  {
    year: 2024,
    label: 'FRC 2024',
    url: './fields/2024.png',
    width_px: 3256,
    height_px: 1616,
    pixels_per_m: 196.85,
    margin_m: 0.0,
  },
  {
    year: 2023,
    label: 'FRC 2023',
    url: './fields/2023.png',
    width_px: 3256,
    height_px: 1578,
    pixels_per_m: 196.85,
    margin_m: 0.0,
  },
  {
    year: 2022,
    label: 'FRC 2022',
    url: './fields/2022.png',
    width_px: 3240,
    height_px: 1620,
    pixels_per_m: 196.85,
    margin_m: 0.0,
  },
];

export const DEFAULT_FRC_YEAR = 2026;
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
