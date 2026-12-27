// React hook managing the FRC season year field background image (2022-2026),
// `Grid only`, and optional user-uploaded local field images with clean
// object-URL lifecycle and SSR safety.

import {useCallback, useEffect, useRef, useState} from 'react';
import {
  fieldPresetDimensionsM,
  FRC_FIELD_PRESETS,
  getFrcFieldPreset,
  selectMatchingFrcYear,
} from '@shared/frc_fields';
import type {FieldBackgroundChoice, FieldDimensions} from './types';

const STORAGE_KEY = 'talos-auto-field-bg-year';

interface LoadedBackground {
  image: HTMLImageElement | null;
  marginM: number;
  url: string | null;
  isCustom: boolean;
  presetDimensionsM: FieldDimensions | null;
}

const EMPTY_LOADED_BACKGROUND: LoadedBackground = {
  image: null,
  marginM: 0,
  url: null,
  isCustom: false,
  presetDimensionsM: null,
};

function readStoredChoice(): FieldBackgroundChoice | null {
  if (typeof window === 'undefined') return null;
  try {
    const raw = window.localStorage.getItem(STORAGE_KEY);
    if (raw === 'none') return {kind: 'none'};
    if (raw) {
      const year = Number(raw);
      if (getFrcFieldPreset(year)) return {kind: 'frc', year};
    }
  } catch {
    // Ignore restricted storage environments.
  }
  return null;
}

function storeChoice(choice: FieldBackgroundChoice): void {
  if (typeof window === 'undefined') return;
  try {
    if (choice.kind === 'frc') {
      window.localStorage.setItem(STORAGE_KEY, String(choice.year));
    } else if (choice.kind === 'none') {
      window.localStorage.setItem(STORAGE_KEY, 'none');
    }
  } catch {
    // Ignore restricted storage environments.
  }
}

export interface FieldBackgroundState {
  choice: FieldBackgroundChoice;
  image: HTMLImageElement | null;
  marginM: number;
  isCustom: boolean;
  presetDimensionsM: FieldDimensions | null;
  selectValue: string;
  customLabel: string | null;
  loadError: string | null;
  selectFrcOption: (value: string) => void;
  setCustomFile: (file: File) => void;
}

export function useFieldBackground(
  field: FieldDimensions,
): FieldBackgroundState {
  const [choice, setChoice] = useState<FieldBackgroundChoice>(
    () => readStoredChoice() ?? {kind: 'frc', year: selectMatchingFrcYear(field)},
  );
  const [userPicked, setUserPicked] = useState<boolean>(
    () => readStoredChoice() !== null,
  );
  const [loaded, setLoaded] = useState<LoadedBackground>(
    EMPTY_LOADED_BACKGROUND,
  );
  const [loadError, setLoadError] = useState<string | null>(null);
  const customUrlRef = useRef<string | null>(null);

  // When a workspace loads new field dimensions and the user hasn't manually
  // overridden the year, auto-match the closest FRC season field image.
  useEffect(() => {
    if (userPicked) return;
    const matched = selectMatchingFrcYear(field);
    setChoice(prev =>
      prev.kind === 'frc' && prev.year === matched
        ? prev
        : {kind: 'frc', year: matched},
    );
  }, [field.length_m, field.width_m, userPicked]);

  // Revoke any custom blob URL on unmount.
  useEffect(() => {
    return () => {
      if (customUrlRef.current) {
        URL.revokeObjectURL(customUrlRef.current);
        customUrlRef.current = null;
      }
    };
  }, []);

  const activePreset =
    choice.kind === 'frc' ? getFrcFieldPreset(choice.year) : null;
  const imageUrl =
    choice.kind === 'frc'
      ? (activePreset?.url ?? null)
      : choice.kind === 'custom'
        ? choice.url
        : null;
  const targetMarginM =
    choice.kind === 'frc'
      ? (activePreset?.margin_m ?? 0)
      : choice.kind === 'custom'
        ? choice.margin_m
        : 0;
  const targetIsCustom = choice.kind === 'custom';
  const targetPresetDims = activePreset
    ? fieldPresetDimensionsM(activePreset)
    : null;
  const targetPresetLengthM = targetPresetDims?.length_m ?? null;
  const targetPresetWidthM = targetPresetDims?.width_m ?? null;

  useEffect(() => {
    if (!imageUrl || typeof Image === 'undefined') {
      setLoaded(EMPTY_LOADED_BACKGROUND);
      setLoadError(null);
      return;
    }
    let cancelled = false;
    const presetDims =
      targetPresetLengthM !== null && targetPresetWidthM !== null
        ? {length_m: targetPresetLengthM, width_m: targetPresetWidthM}
        : null;
    const img = new Image();
    img.onload = () => {
      if (!cancelled) {
        setLoaded({
          image: img,
          marginM: targetMarginM,
          url: imageUrl,
          isCustom: targetIsCustom,
          presetDimensionsM: presetDims,
        });
        setLoadError(null);
      }
    };
    img.onerror = () => {
      if (!cancelled) {
        setLoaded(EMPTY_LOADED_BACKGROUND);
        setLoadError(`Could not load field image (${imageUrl})`);
      }
    };
    img.src = imageUrl;
    return () => {
      cancelled = true;
      img.onload = null;
      img.onerror = null;
    };
  }, [
    imageUrl,
    targetMarginM,
    targetIsCustom,
    targetPresetLengthM,
    targetPresetWidthM,
  ]);

  const selectFrcOption = useCallback((value: string) => {
    const revokeCustomUrl = () => {
      if (customUrlRef.current) {
        URL.revokeObjectURL(customUrlRef.current);
        customUrlRef.current = null;
      }
    };
    setUserPicked(true);
    if (value === 'none') {
      revokeCustomUrl();
      const next: FieldBackgroundChoice = {kind: 'none'};
      setChoice(next);
      storeChoice(next);
      return;
    }
    const year = Number(value);
    if (FRC_FIELD_PRESETS.some(p => p.year === year)) {
      revokeCustomUrl();
      const next: FieldBackgroundChoice = {kind: 'frc', year};
      setChoice(next);
      storeChoice(next);
    }
  }, []);

  const setCustomFile = useCallback((file: File) => {
    if (typeof URL === 'undefined' || typeof URL.createObjectURL !== 'function') {
      return;
    }
    if (customUrlRef.current) {
      URL.revokeObjectURL(customUrlRef.current);
    }
    const url = URL.createObjectURL(file);
    customUrlRef.current = url;
    setUserPicked(true);
    setChoice({kind: 'custom', label: file.name, url, margin_m: 0});
  }, []);

  const selectValue =
    choice.kind === 'frc'
      ? String(choice.year)
      : choice.kind === 'custom'
        ? 'custom'
        : 'none';

  return {
    choice,
    image: loaded.image,
    marginM: loaded.marginM,
    isCustom: loaded.isCustom,
    presetDimensionsM: loaded.presetDimensionsM,
    selectValue,
    customLabel: choice.kind === 'custom' ? choice.label : null,
    loadError,
    selectFrcOption,
    setCustomFile,
  };
}
