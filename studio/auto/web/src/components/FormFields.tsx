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
}) => (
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
  </div>
);

export interface TextFieldProps {
  id: string;
  label: string;
  unit?: string;
  value: string;
  placeholder?: string;
  list?: string;
  disabled?: boolean;
  labelSrOnly?: boolean;
  testId?: string;
  onChange: (value: string) => void;
  children?: React.ReactNode;
}

export const TextField: React.FC<TextFieldProps> = ({
  id,
  label,
  unit,
  value,
  placeholder,
  list,
  disabled,
  labelSrOnly,
  testId,
  onChange,
  children,
}) => (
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
      onChange={e => onChange(e.target.value)}
      data-testid={testId}
    />
    {children}
  </div>
);

function useNativeDialog(open: boolean, onClose: () => void) {
  const ref = useRef<HTMLDialogElement | null>(null);
  useEffect(() => {
    const el = ref.current;
    if (!el) return;
    if (open && !el.open) {
      el.showModal();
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
