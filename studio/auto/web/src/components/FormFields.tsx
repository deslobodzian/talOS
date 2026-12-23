// Shared form field & native `<dialog>` primitives for the Auto Builder UI.

import React, {useEffect, useRef} from 'react';
import {IconClose} from './Icons';

export function parseFiniteInput(raw: string): number | null {
  const n = Number(raw);
  return Number.isFinite(n) ? n : null;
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
        value={value}
        disabled={disabled}
        aria-describedby={describedBy}
        aria-invalid={error ? true : undefined}
        onChange={e => {
          const raw = e.target.value;
          if (onRawChange) {
            onRawChange(raw);
            return;
          }
          if (onClear && raw === '') {
            onClear();
            return;
          }
          const v = parseFiniteInput(raw);
          if (v !== null) onNumber?.(v);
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

function useNativeDialog(open: boolean, onClose: () => void) {
  const ref = useRef<HTMLDialogElement | null>(null);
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
    el.addEventListener('cancel', handleCancel);
    return () => el.removeEventListener('cancel', handleCancel);
  }, [onClose]);

  return ref;
}

export interface ModalDialogProps {
  open: boolean;
  titleId: string;
  title: React.ReactNode;
  wide?: boolean;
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
  testId,
  onClose,
  onSubmit,
  footer,
  children,
}) => {
  const ref = useNativeDialog(open, onClose);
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
    >
      {onSubmit ? <form onSubmit={onSubmit}>{content}</form> : content}
    </dialog>
  );
};
