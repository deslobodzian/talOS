// Shared form field & native `<dialog>` primitives for the Auto Builder UI.

import React, {useEffect, useRef, useState} from 'react';
import {IconClose} from './Icons';

export function parseFiniteInput(raw: string): number | null {
  if (raw.trim() === '') return null;
  const n = Number(raw);
  return Number.isFinite(n) ? n : null;
}

function formatNumericValue(value: number | string): string {
  return value === '' ? '' : String(value);
}

export interface NumberFieldProps {
  id: string;
  label: string;
  unit?: string;
  hint?: string;
  error?: string;
  value: number | string;
  step: string;
  min?: string;
  max?: string;
  placeholder?: string;
  disabled?: boolean;
  testId?: string;
  onNumber?: (value: number) => void;
  onClear?: () => void;
  onRawChange?: (raw: string) => void;
}

export const NumberField: React.FC<NumberFieldProps> = ({
  id,
  label,
  unit,
  hint,
  error,
  value,
  step,
  min,
  max,
  placeholder,
  disabled,
  testId,
  onNumber,
  onClear,
  onRawChange,
}) => {
  const propStr = formatNumericValue(value);
  const [draft, setDraft] = useState<string>(propStr);
  const [isFocused, setIsFocused] = useState(false);
  const prevIdRef = useRef(id);
  const prevPropRef = useRef<number | string>(value);
  const lastCommittedRef = useRef<number | string | null>(null);

  const minNum = min !== undefined ? parseFiniteInput(min) : null;
  const maxNum = max !== undefined ? parseFiniteInput(max) : null;
  const isWithinBounds = (n: number): boolean =>
    (minNum === null || n >= minNum) && (maxNum === null || n <= maxNum);

  useEffect(() => {
    if (prevIdRef.current !== id) {
      prevIdRef.current = id;
      prevPropRef.current = value;
      lastCommittedRef.current = null;
      setIsFocused(false);
      setDraft(formatNumericValue(value));
      return;
    }
    if (!isFocused) {
      prevPropRef.current = value;
      lastCommittedRef.current = null;
      setDraft(formatNumericValue(value));
      return;
    }
    if (value !== prevPropRef.current) {
      prevPropRef.current = value;
      if (value !== lastCommittedRef.current) {
        setDraft(formatNumericValue(value));
      }
    }
  }, [id, isFocused, value]);

  const commitOrRevertDraft = (inputEl: HTMLInputElement) => {
    const hasBadInput = Boolean(inputEl.validity?.badInput);
    if (hasBadInput) {
      const reverted = formatNumericValue(value);
      setDraft(reverted);
      inputEl.value = reverted;
      return;
    }
    if (onRawChange) {
      lastCommittedRef.current = draft;
      onRawChange(draft);
      return;
    }
    if (draft.trim() === '') {
      if (onClear) {
        lastCommittedRef.current = '';
        onClear();
      } else {
        setDraft(formatNumericValue(value));
      }
      return;
    }
    const parsed = parseFiniteInput(draft);
    if (parsed !== null && isWithinBounds(parsed)) {
      if (parsed !== value) {
        lastCommittedRef.current = parsed;
        onNumber?.(parsed);
      }
      setDraft(String(parsed));
    } else {
      setDraft(formatNumericValue(value));
    }
  };

  const describedByIds: string[] = [];
  if (hint) describedByIds.push(`${id}-hint`);
  if (error) describedByIds.push(`${id}-error`);
  const describedBy =
    describedByIds.length > 0 ? describedByIds.join(' ') : undefined;

  return (
    <div className="field-group">
      <label className="field-label" htmlFor={id}>
        <span>{label}</span>
        {unit && <span className="field-unit">{unit}</span>}
      </label>
      <input
        id={id}
        className="input mono"
        type="number"
        step={step}
        min={min}
        max={max}
        placeholder={placeholder}
        value={isFocused ? draft : propStr}
        disabled={disabled}
        aria-describedby={describedBy}
        aria-invalid={error ? true : undefined}
        onFocus={() => {
          setIsFocused(true);
          setDraft(formatNumericValue(value));
          lastCommittedRef.current = null;
        }}
        onBlur={e => {
          setIsFocused(false);
          commitOrRevertDraft(e.currentTarget);
        }}
        onKeyDown={e => {
          if (e.key === 'Enter' && !e.nativeEvent.isComposing) {
            commitOrRevertDraft(e.currentTarget);
          }
        }}
        onChange={e => {
          const raw = e.target.value;
          const hasBadInput = Boolean(e.target.validity?.badInput);
          setDraft(raw);
          if (hasBadInput) {
            // Preserve partial input such as "-", "0.", or "-0." in Chrome's
            // <input type="number"> without clearing or committing a bogus 0.
            return;
          }
          if (onRawChange) {
            lastCommittedRef.current = raw;
            onRawChange(raw);
            return;
          }
          if (raw.trim() === '') {
            if (onClear) {
              lastCommittedRef.current = '';
              onClear();
            }
            return;
          }
          const v = parseFiniteInput(raw);
          if (v !== null && isWithinBounds(v)) {
            lastCommittedRef.current = v;
            onNumber?.(v);
          }
        }}
        data-testid={testId}
      />
      {hint && (
        <p id={`${id}-hint`} className="field-hint">
          {hint}
        </p>
      )}
      {error && (
        <p id={`${id}-error`} className="field-error" role="alert">
          {error}
        </p>
      )}
    </div>
  );
};

export interface TextFieldProps {
  id: string;
  label: string;
  unit?: string;
  hint?: string;
  error?: string;
  value: string;
  placeholder?: string;
  list?: string;
  disabled?: boolean;
  labelSrOnly?: boolean;
  autoFocus?: boolean;
  testId?: string;
  onChange: (value: string) => void;
  onFocus?: React.FocusEventHandler<HTMLInputElement>;
  onBlur?: React.FocusEventHandler<HTMLInputElement>;
  onKeyDown?: React.KeyboardEventHandler<HTMLInputElement>;
  children?: React.ReactNode;
}

export const TextField: React.FC<TextFieldProps> = ({
  id,
  label,
  unit,
  hint,
  error,
  value,
  placeholder,
  list,
  disabled,
  labelSrOnly,
  autoFocus,
  testId,
  onChange,
  onFocus,
  onBlur,
  onKeyDown,
  children,
}) => {
  const describedByIds: string[] = [];
  if (hint) describedByIds.push(`${id}-hint`);
  if (error) describedByIds.push(`${id}-error`);
  const describedBy =
    describedByIds.length > 0 ? describedByIds.join(' ') : undefined;

  return (
    <div className="field-group">
      {labelSrOnly ? (
        <label className="sr-only" htmlFor={id}>
          {label}
        </label>
      ) : (
        <label className="field-label" htmlFor={id}>
          <span>{label}</span>
          {unit && <span className="field-unit">{unit}</span>}
        </label>
      )}
      <input
        id={id}
        className="input mono"
        type="text"
        list={list}
        placeholder={placeholder}
        value={value}
        disabled={disabled}
        autoFocus={autoFocus}
        data-autofocus={autoFocus ? 'true' : undefined}
        aria-describedby={describedBy}
        aria-invalid={error ? true : undefined}
        onChange={e => onChange(e.target.value)}
        onFocus={onFocus}
        onBlur={onBlur}
        onKeyDown={onKeyDown}
        data-testid={testId}
      />
      {hint && (
        <p id={`${id}-hint`} className="field-hint">
          {hint}
        </p>
      )}
      {error && (
        <p id={`${id}-error`} className="field-error" role="alert">
          {error}
        </p>
      )}
      {children}
    </div>
  );
};

function isPointOutsideRect(
  clientX: number,
  clientY: number,
  rect: DOMRect,
): boolean {
  return (
    clientX < rect.left ||
    clientX > rect.right ||
    clientY < rect.top ||
    clientY > rect.bottom
  );
}

function useNativeDialog(
  open: boolean,
  onClose: () => void,
  lightDismiss: boolean,
) {
  const ref = useRef<HTMLDialogElement | null>(null);
  const openRef = useRef(open);
  openRef.current = open;
  const pointerDownOutsideRef = useRef(false);

  useEffect(() => {
    const el = ref.current;
    if (!el) return;
    if (open && !el.open) {
      el.showModal();
      const focusTarget = el.querySelector<HTMLElement>(
        '[autofocus], [data-autofocus="true"]',
      );
      focusTarget?.focus();
    } else if (!open && el.open) {
      el.close();
    }
  }, [open]);

  useEffect(() => {
    const el = ref.current;
    if (!el) return;
    const handleCancel = (e: Event) => {
      e.preventDefault();
      onClose();
    };
    // Sync React state if the browser closes <dialog> natively (e.g. repeated
    // Esc without user activation, platform back gesture, or closedby="any").
    const handleClose = () => {
      if (openRef.current) {
        onClose();
      }
    };
    el.addEventListener('cancel', handleCancel);
    el.addEventListener('close', handleClose);
    return () => {
      el.removeEventListener('cancel', handleCancel);
      el.removeEventListener('close', handleClose);
    };
  }, [onClose]);

  useEffect(() => {
    const el = ref.current;
    if (!el || !lightDismiss) {
      pointerDownOutsideRef.current = false;
      return;
    }
    const handlePointerDown = (e: PointerEvent) => {
      if (e.button !== 0 || e.target !== el) {
        pointerDownOutsideRef.current = false;
        return;
      }
      pointerDownOutsideRef.current = isPointOutsideRect(
        e.clientX,
        e.clientY,
        el.getBoundingClientRect(),
      );
    };
    const handlePointerUp = (e: PointerEvent) => {
      const startedOutside = pointerDownOutsideRef.current;
      pointerDownOutsideRef.current = false;
      if (!startedOutside || e.target !== el) return;
      if (isPointOutsideRect(e.clientX, e.clientY, el.getBoundingClientRect())) {
        onClose();
      }
    };
    el.addEventListener('pointerdown', handlePointerDown);
    el.addEventListener('pointerup', handlePointerUp);
    return () => {
      pointerDownOutsideRef.current = false;
      el.removeEventListener('pointerdown', handlePointerDown);
      el.removeEventListener('pointerup', handlePointerUp);
    };
  }, [lightDismiss, onClose]);

  return ref;
}

export interface ModalDialogProps {
  open: boolean;
  titleId: string;
  title: React.ReactNode;
  wide?: boolean;
  lightDismiss?: boolean;
  testId?: string;
  onClose: () => void;
  onSubmit?: (e: React.FormEvent) => void;
  footer: React.ReactNode;
  children: React.ReactNode;
}

export const ModalDialog: React.FC<ModalDialogProps> = ({
  open,
  titleId,
  title,
  wide = false,
  lightDismiss = false,
  testId,
  onClose,
  onSubmit,
  footer,
  children,
}) => {
  const ref = useNativeDialog(open, onClose, lightDismiss);
  const closedByProps: Record<string, string> = {
    closedby: lightDismiss ? 'any' : 'closerequest',
  };
  const content = (
    <>
      <div className="dialog-head">
        <h2 id={titleId} className="dialog-title">
          {title}
        </h2>
        <button
          type="button"
          className="btn btn-icon"
          onClick={onClose}
          aria-label="Close dialog"
        >
          <IconClose />
        </button>
      </div>
      <div className="dialog-body">{children}</div>
      <div className="dialog-foot">{footer}</div>
    </>
  );

  return (
    <dialog
      ref={ref}
      className={wide ? 'auto-dialog auto-dialog-wide' : 'auto-dialog'}
      aria-labelledby={titleId}
      data-testid={testId}
      {...closedByProps}
    >
      {onSubmit ? <form onSubmit={onSubmit}>{content}</form> : content}
    </dialog>
  );
};
