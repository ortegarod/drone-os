import React, { useEffect, useRef, useState } from 'react';
import { ChevronDown, ChevronRight, Check, OctagonX } from 'lucide-react';
import './ui.css';

export * as Icons from 'lucide-react';

export type StatusTone = 'ok' | 'busy' | 'warn' | 'bad' | 'off';

/**
 * Shared v1 status states used everywhere:
 * OK (green), WARN (amber), CRIT / BLOCK (red), STALE / N/A (grey dashed), AI (purple), INFO / selected (blue).
 * Every StatusBadge renders BOTH a word and a color — never color alone.
 */
export type SemanticState = 'ok' | 'warn' | 'crit' | 'stale' | 'ai' | 'info';

const DEFAULT_STATE_WORD: Record<SemanticState, string> = {
  ok: 'OK',
  warn: 'WARN',
  crit: 'CRIT',
  stale: 'STALE',
  ai: 'AI',
  info: 'INFO',
};

export interface StatusBadgeProps {
  state: SemanticState;
  label?: React.ReactNode;
  mono?: boolean;
  title?: string;
  className?: string;
}

export const StatusBadge: React.FC<StatusBadgeProps> = ({
  state,
  label,
  mono = false,
  title,
  className = '',
}) => (
  <span
    className={`ui-state ui-state--${state}${mono ? ' mono' : ''}${className ? ' ' + className : ''}`}
    title={title}
  >
    {label ?? DEFAULT_STATE_WORD[state]}
  </span>
);

export interface StatusDotProps {
  tone: StatusTone;
  pulse?: boolean;
  title?: string;
  className?: string;
}

export const StatusDot: React.FC<StatusDotProps> = ({ tone, pulse, title, className = '' }) => (
  <span
    className={`dot ui-dot ui-dot--${tone}${pulse ? ' ui-dot--pulse' : ''}${className ? ' ' + className : ''}`}
    title={title}
    aria-hidden={!title}
  />
);

export interface BadgeProps {
  tone?: StatusTone | 'accent' | 'neutral' | 'ai' | 'stale';
  mono?: boolean;
  title?: string;
  className?: string;
  children: React.ReactNode;
}

export const Badge: React.FC<BadgeProps> = ({
  tone = 'neutral',
  mono = false,
  title,
  className = '',
  children,
}) => (
  <span
    className={`cc-pill ${tone} ui-badge ui-badge--${tone}${mono ? ' ui-badge--mono' : ''}${className ? ' ' + className : ''}`}
    title={title}
  >
    {children}
  </span>
);

export interface ButtonProps extends React.ButtonHTMLAttributes<HTMLButtonElement> {
  variant?: 'secondary' | 'primary' | 'accent' | 'success' | 'warn' | 'danger' | 'ghost';
  size?: 'sm' | 'md' | 'lg';
  wide?: boolean;
  active?: boolean;
  disabledReason?: string;
}

export const Button: React.FC<ButtonProps> = ({
  variant = 'secondary',
  size = 'md',
  wide = false,
  active = false,
  disabled,
  disabledReason,
  title,
  className = '',
  children,
  ...rest
}) => {
  const effectiveTitle = disabled && disabledReason ? disabledReason : title;
  const legacyVariant =
    variant === 'success' ? 'go' : variant === 'warn' ? 'warn' : active ? 'armed' : '';
  const btn = (
    <button
      type="button"
      disabled={disabled}
      title={effectiveTitle}
      aria-label={rest['aria-label'] || (typeof children === 'string' ? children : undefined)}
      data-disabled-reason={disabled && disabledReason ? disabledReason : undefined}
      className={`ui-btn ui-btn--${variant}${size === 'sm' ? ' ui-btn--sm' : size === 'lg' ? ' ui-btn--lg' : ''}${wide ? ' ui-btn--wide wide' : ''}${active ? ' ui-btn--active' : ''}${legacyVariant ? ' ' + legacyVariant : ''}${className ? ' ' + className : ''}`}
      {...rest}
    >
      {children}
    </button>
  );
  if (disabled && disabledReason) {
    return (
      <span className={`ui-btn-wrap${wide ? ' ui-btn-wrap--wide' : ''}`} title={disabledReason}>
        {btn}
      </span>
    );
  }
  return btn;
};

export interface HoldKillButtonProps {
  drone: string;
  disabled?: boolean;
  disabledReason?: string;
  title?: string;
  holdMs?: number;
  label?: string;
  onConfirm: () => void;
}

/**
 * Press-and-hold emergency stop (2s continuous hold by default with progress fill).
 * Safe against accidental clicks and keyboard Enter/Space activation; never blocked
 * by unrelated busy/telemetry states.
 */
export const HoldKillButton: React.FC<HoldKillButtonProps> = ({
  drone,
  disabled = false,
  disabledReason,
  title,
  holdMs = 2000,
  label = 'EMERGENCY STOP',
  onConfirm,
}) => {
  const [progress, setProgress] = useState(0);
  const [nudge, setNudge] = useState(false);
  const startRef = useRef<number | null>(null);
  const rafRef = useRef<number | null>(null);
  const firedRef = useRef(false);
  const nudgeTimerRef = useRef<ReturnType<typeof setTimeout> | null>(null);
  const onConfirmRef = useRef(onConfirm);
  onConfirmRef.current = onConfirm;
  const disabledRef = useRef(disabled);
  disabledRef.current = disabled;
  const secs = Math.round(holdMs / 100) / 10;

  const stopHold = (wasShortTap = false) => {
    if (rafRef.current != null) {
      cancelAnimationFrame(rafRef.current);
      rafRef.current = null;
    }
    startRef.current = null;
    setProgress(0);
    if (wasShortTap && !firedRef.current) {
      setNudge(true);
      if (nudgeTimerRef.current) clearTimeout(nudgeTimerRef.current);
      nudgeTimerRef.current = setTimeout(() => setNudge(false), 1800);
    }
    firedRef.current = false;
  };

  useEffect(() => {
    if (disabled && startRef.current != null) {
      stopHold(false);
    }
  }, [disabled]);

  useEffect(() => {
    if (startRef.current != null) {
      stopHold(false);
    }
  }, [drone]);

  useEffect(() => () => {
    if (rafRef.current != null) cancelAnimationFrame(rafRef.current);
    if (nudgeTimerRef.current) clearTimeout(nudgeTimerRef.current);
  }, []);

  const onPointerDown = (e: React.PointerEvent<HTMLButtonElement>) => {
    if (disabled) return;
    if (e.pointerType === 'mouse' && e.button !== 0) return;
    e.preventDefault();
    firedRef.current = false;
    setNudge(false);
    const t0 = performance.now();
    startRef.current = t0;

    const tick = (now: number) => {
      if (startRef.current == null || disabledRef.current) {
        if (startRef.current != null) stopHold(false);
        return;
      }
      const elapsed = now - t0;
      const pct = Math.min(1, elapsed / holdMs);
      setProgress(pct);
      if (pct >= 1) {
        firedRef.current = true;
        startRef.current = null;
        rafRef.current = null;
        setProgress(0);
        onConfirmRef.current();
        return;
      }
      rafRef.current = requestAnimationFrame(tick);
    };
    rafRef.current = requestAnimationFrame(tick);
  };

  const onPointerUpOrCancel = () => {
    if (startRef.current != null) {
      const elapsed = performance.now() - startRef.current;
      stopHold(elapsed < holdMs);
    }
  };

  const onKeyDown = (e: React.KeyboardEvent<HTMLButtonElement>) => {
    if (disabled) return;
    if (e.key === 'Enter' || e.key === ' ') {
      e.preventDefault();
      e.stopPropagation();
      setNudge(true);
      if (nudgeTimerRef.current) clearTimeout(nudgeTimerRef.current);
      nudgeTimerRef.current = setTimeout(() => setNudge(false), 1800);
    }
  };

  const onClick = (e: React.MouseEvent<HTMLButtonElement>) => {
    e.preventDefault();
  };

  const holding = progress > 0;
  const pctText = Math.round(progress * 100);
  const titleText =
    disabled && disabledReason
      ? disabledReason
      : title ??
        `Emergency stop for ${drone || 'selected drone'}: PX4 force-disarm, motors stop at once; if flying it falls. Press and hold ${secs} s.`;

  return (
    <span className="ui-btn-wrap" title={titleText}>
      <button
        type="button"
        disabled={disabled}
        title={titleText}
        data-testid="emergency-stop"
        className={`kill ui-kill-btn${holding ? ' ui-kill-btn--holding' : ''}`}
        onPointerDown={onPointerDown}
        onPointerUp={onPointerUpOrCancel}
        onPointerLeave={onPointerUpOrCancel}
        onPointerCancel={onPointerUpOrCancel}
        onBlur={() => stopHold(false)}
        onKeyDown={onKeyDown}
        onClick={onClick}
      >
        <span className="ui-kill-fill" style={{ width: `${pctText}%` }} />
        <span className="ui-kill-label">
          <OctagonX className="ui-icon" />
          {holding ? (
            <span>STOPPING… <span className="mono">{pctText}%</span></span>
          ) : nudge ? (
            <span>HOLD <span className="mono">{secs}S</span> TO STOP</span>
          ) : (
            label
          )}
        </span>
      </button>
    </span>
  );
};

export interface PanelProps {
  title?: React.ReactNode;
  subtitle?: React.ReactNode;
  actions?: React.ReactNode;
  collapsible?: boolean;
  collapsed?: boolean;
  onToggleCollapse?: () => void;
  collapseLabel?: string;
  className?: string;
  bodyClassName?: string;
  as?: 'section' | 'aside' | 'footer' | 'div';
  children?: React.ReactNode;
}

export const Panel: React.FC<PanelProps> = ({
  title,
  subtitle,
  actions,
  collapsible = false,
  collapsed = false,
  onToggleCollapse,
  collapseLabel,
  className = '',
  bodyClassName = '',
  as: Tag = 'section',
  children,
}) => (
  <Tag className={`ui-panel${collapsed ? ' is-collapsed' : ''}${className ? ' ' + className : ''}`}>
    {(title || actions || collapsible) && (
      <div className="ui-panel-header">
        <div className="ui-panel-title-group">
          {title && <span className="ui-panel-title">{title}</span>}
          {!collapsed && subtitle && <span className="ui-panel-subtitle">{subtitle}</span>}
        </div>
        <div className="ui-panel-actions">
          {!collapsed && actions}
          {collapsible && onToggleCollapse && (
            <button
              type="button"
              className="ui-panel-collapse-btn"
              onClick={onToggleCollapse}
              title={collapseLabel || (collapsed ? 'Expand panel' : 'Collapse panel')}
              aria-expanded={!collapsed}
            >
              {collapsed ? <ChevronRight className="ui-icon" /> : <ChevronDown className="ui-icon" />}
            </button>
          )}
        </div>
      </div>
    )}
    {!collapsed && <div className={`ui-panel-body${bodyClassName ? ' ' + bodyClassName : ''}`}>{children}</div>}
  </Tag>
);

export interface SegmentedOption<T extends string = string> {
  id: T;
  label: React.ReactNode;
  dot?: boolean;
  title?: string;
}

export interface SegmentedControlProps<T extends string = string> {
  options: Array<SegmentedOption<T>>;
  value: T;
  onChange: (id: T) => void;
  ariaLabel?: string;
  className?: string;
}

export function SegmentedControl<T extends string = string>({
  options,
  value,
  onChange,
  ariaLabel,
  className = '',
}: SegmentedControlProps<T>) {
  return (
    <div className={`mn-seg ui-segmented${className ? ' ' + className : ''}`} role="tablist" aria-label={ariaLabel}>
      {options.map(opt => {
        const active = opt.id === value;
        return (
          <button
            key={opt.id}
            type="button"
            role="tab"
            aria-selected={active}
            title={opt.title}
            className={`ui-segmented-btn${active ? ' is-active sel' : ''}`}
            onClick={() => onChange(opt.id)}
          >
            <span>{opt.label}</span>
            {opt.dot && <i className="mn-dot" />}
          </button>
        );
      })}
    </div>
  );
}

export const FieldRow: React.FC<{
  label: React.ReactNode;
  className?: string;
  children: React.ReactNode;
}> = ({ label, className = '', children }) => (
  <div className={`cc-row ui-field-row${className ? ' ' + className : ''}`}>
    <label className="ui-field-label">{label}</label>
    {children}
  </div>
);

export const EmptyState: React.FC<{
  title: string;
  detail?: string;
  className?: string;
}> = ({ title, detail, className = '' }) => (
  <div className={`cc-empty ui-empty${className ? ' ' + className : ''}`}>
    <div className="ui-empty-title">{title}</div>
    {detail && <div className="ui-empty-detail">{detail}</div>}
  </div>
);

/** Floating glass container. Position it with className or style. */
export const Glass: React.FC<
  React.HTMLAttributes<HTMLElement> & {
    float?: boolean;
    as?: 'div' | 'section' | 'aside' | 'footer' | 'nav';
  }
> = ({ float = false, as: Tag = 'div', className = '', children, ...rest }) => (
  <Tag className={`ui-glass${float ? ' ui-float' : ''}${className ? ' ' + className : ''}`} {...rest}>
    {children}
  </Tag>
);

/** Floating glass pill bar for map tools and drawing tools. */
export const ToolBar: React.FC<React.HTMLAttributes<HTMLDivElement> & { float?: boolean; vertical?: boolean }> = ({
  float = true,
  vertical = false,
  className = '',
  children,
  ...rest
}) => (
  <div
    className={`ui-glass ui-toolbar${float ? ' ui-float' : ''}${vertical ? ' ui-toolbar--vertical' : ''}${className ? ' ' + className : ''}`}
    {...rest}
  >
    {children}
  </div>
);

export interface ChipProps extends React.HTMLAttributes<HTMLElement> {
  tone?: 'neutral' | 'warn' | 'crit' | 'ok' | 'active';
  icon?: React.ReactNode;
  onClick?: () => void;
}
/** Compact holder for status/info in bars. Renders a button when clickable. */
export const Chip: React.FC<ChipProps> = ({ tone = 'neutral', icon, onClick, className = '', children, ...rest }) => {
  const cls = `ui-chip${tone !== 'neutral' ? ' ui-chip--' + tone : ''}${className ? ' ' + className : ''}`;
  return onClick
    ? <button type="button" className={cls} onClick={onClick} {...rest}>{icon}{children}</button>
    : <span className={cls} {...rest}>{icon}{children}</span>;
};

export interface CardProps extends Omit<React.ButtonHTMLAttributes<HTMLButtonElement>, 'title'> {
  title: React.ReactNode;
  tooltip?: string;
  status?: React.ReactNode;
  sub?: React.ReactNode;
  meta?: React.ReactNode;
  selected?: boolean;
  critical?: boolean;
}
/** Selectable list row: drone, flight, site. Selecting never takes control. */
export const Card: React.FC<CardProps> = ({ title, tooltip, status, sub, meta, selected, critical, className = '', children, ...rest }) => (
  <button type="button" title={tooltip} aria-pressed={selected} className={`ui-card${selected ? ' is-selected' : ''}${critical ? ' ui-card--crit' : ''}${className ? ' ' + className : ''}`} {...rest}>
    <div className="ui-card-row"><span className="ui-card-title">{title}</span>{status}</div>
    {sub && <div className="ui-card-sub">{sub}</div>}
    {children}
    {meta && <div className="ui-card-meta">{meta}</div>}
  </button>
);

/** Compact horizontal progress bar inside drone cards. */
export const ProgressBar: React.FC<{ value: number; title?: string; className?: string }> = ({ value, title, className = '' }) => {
  const clamped = Math.max(0, Math.min(100, Math.round(value)));
  return (
    <div
      className={`ui-progress${className ? ' ' + className : ''}`}
      role="progressbar"
      aria-valuemin={0}
      aria-valuemax={100}
      aria-valuenow={clamped}
      title={title}
    >
      <i style={{ width: `${clamped}%` }} />
    </div>
  );
};

export interface TileProps extends React.ButtonHTMLAttributes<HTMLButtonElement> {
  icon: React.ReactNode;
  label: React.ReactNode;
  hint?: React.ReactNode;
  selected?: boolean;
}
export const Tile: React.FC<TileProps> = ({ icon, label, hint, selected, className = '', ...rest }) => (
  <button type="button" aria-pressed={selected} className={`ui-tile${selected ? ' is-selected' : ''}${className ? ' ' + className : ''}`} {...rest}>
    {icon}<span>{label}</span>{hint && <small>{hint}</small>}
  </button>
);

export const STEPS = ['Plan', 'Preflight', 'Fly', 'Review'] as const;
/** Plan > Preflight > Fly > Review. current is 0-based. */
export const StepBar: React.FC<{
  current: number;
  clickableSteps?: number[];
  onStepClick?: (index: number) => void;
  className?: string;
}> = ({ current, clickableSteps = [], onStepClick, className = '' }) => (
  <nav className={`ui-steps${className ? ' ' + className : ''}`} aria-label="Mission steps">
    {STEPS.map((s, i) => {
      const cls = `ui-step${i === current ? ' is-current' : i < current ? ' is-done' : ''}`;
      const canClick = onStepClick && i !== current && clickableSteps.includes(i);
      return (
        <React.Fragment key={s}>
          {i > 0 && <i className="ui-step-sep" />}
          {canClick ? (
            <button
              type="button"
              className={`${cls} ui-step--btn`}
              onClick={() => onStepClick(i)}
            >
              <b>{i < current ? <Check className="ui-icon--sm" /> : <span className="mono">{i + 1}</span>}</b>
              {s}
            </button>
          ) : (
            <span className={cls} aria-current={i === current ? 'step' : undefined}>
              <b>{i < current ? <Check className="ui-icon--sm" /> : <span className="mono">{i + 1}</span>}</b>
              {s}
            </span>
          )}
        </React.Fragment>
      );
    })}
  </nav>
);

export type CheckState = 'pass' | 'warn' | 'block' | 'na';
const CHECK_MAP: Record<CheckState, [SemanticState, string]> = { pass: ['ok', 'PASS'], warn: ['warn', 'WARN'], block: ['crit', 'BLOCK'], na: ['stale', 'N/A'] };

export interface CheckRowProps {
  state: CheckState;
  label: React.ReactNode;
  detail?: React.ReactNode;
  action?: React.ReactNode;
  expanded?: boolean;
  onToggle?: () => void;
  children?: React.ReactNode;
  checkId?: string;
  apiOk?: boolean;
}

/** One preflight line: state word, what it checks, optional detail, expandable raw panel & admin actions. */
export const CheckRow: React.FC<CheckRowProps> = ({
  state,
  label,
  detail,
  action,
  expanded = false,
  onToggle,
  children,
  checkId,
  apiOk,
}) => (
  <div
    className="ui-check-wrap"
    data-check={checkId}
    data-ok={apiOk !== undefined ? (apiOk ? '1' : '0') : undefined}
  >
    <div
      className={`ui-check${onToggle ? ' ui-check--interactive' : ''}`}
      onClick={onToggle}
      role={onToggle ? 'button' : undefined}
      tabIndex={onToggle ? 0 : undefined}
      aria-expanded={onToggle ? expanded : undefined}
      onKeyDown={
        onToggle
          ? e => {
              if (e.key === 'Enter' || e.key === ' ') {
                e.preventDefault();
                onToggle();
              }
            }
          : undefined
      }
    >
      <StatusBadge state={CHECK_MAP[state][0]} label={CHECK_MAP[state][1]} className="ui-check-state" />
      <div className="ui-check-text">{label}{detail && <small>{detail}</small>}</div>
      {action ?? (
        onToggle && (
          <span className="ui-check-more">
            Details {expanded ? <ChevronDown className="ui-icon--sm" /> : <ChevronRight className="ui-icon--sm" />}
          </span>
        )
      )}
    </div>
    {expanded && children && <div className="ui-check-panel">{children}</div>}
  </div>
);

/** Label/value line with optional icon and status dot. */
export const KeyValue: React.FC<{ icon?: React.ReactNode; label: React.ReactNode; value: React.ReactNode; tone?: StatusTone; className?: string }> = ({
  icon,
  label,
  value,
  tone,
  className = '',
}) => (
  <div className={`ui-kv${className ? ' ' + className : ''}`}>
    <span className="ui-kv-label">{icon}{label}</span>
    <span className="ui-kv-value">{value}{tone && <StatusDot tone={tone} />}</span>
  </div>
);

/** Section heading inside a panel. Sentence case, no eyebrow caps. */
export const Section: React.FC<{ children: React.ReactNode; className?: string }> = ({ children, className = '' }) => (
  <h3 className={`ui-section${className ? ' ' + className : ''}`}>{children}</h3>
);

/** Mission progress: one segment per photo/waypoint. */
export const Segments: React.FC<{ total: number; done: number; active?: boolean; className?: string }> = ({
  total,
  done,
  active = true,
  className = '',
}) => (
  <div
    className={`ui-segs${className ? ' ' + className : ''}`}
    style={{ gridTemplateColumns: `repeat(${Math.max(total, 1)}, 1fr)` }}
    role="progressbar"
    aria-valuemin={0}
    aria-valuemax={total}
    aria-valuenow={done}
  >
    {Array.from({ length: total }, (_, i) => (
      <i key={i} className={i < done ? 'is-done' : active && i === done ? 'is-current' : ''} />
    ))}
  </div>
);

/** Input box pairing a field with a trailing muted unit label (e.g. m above Home, m/s). */
export interface UnitInputProps extends Omit<React.InputHTMLAttributes<HTMLInputElement>, 'size'> {
  unit?: React.ReactNode;
  mono?: boolean;
  wrapClassName?: string;
}

export const UnitInput: React.FC<UnitInputProps> = ({
  unit,
  mono = true,
  wrapClassName = '',
  className = '',
  ...rest
}) => (
  <span className={`ui-unit-input${rest.disabled ? ' is-disabled' : ''}${wrapClassName ? ' ' + wrapClassName : ''}`}>
    <input
      {...rest}
      className={`ui-unit-field${mono ? ' mono' : ''}${className ? ' ' + className : ''}`}
    />
    {unit && <small className="ui-unit-suffix">{unit}</small>}
  </span>
);

/** Select dropdown with trailing Lucide chevron and optional inline badge. */
export interface SelectFieldProps extends React.SelectHTMLAttributes<HTMLSelectElement> {
  badge?: React.ReactNode;
  wrapClassName?: string;
}

export const SelectField: React.FC<SelectFieldProps> = ({
  badge,
  wrapClassName = '',
  className = '',
  children,
  ...rest
}) => (
  <div className={`ui-select-wrap${rest.disabled ? ' is-disabled' : ''}${wrapClassName ? ' ' + wrapClassName : ''}`}>
    <select
      {...rest}
      className={`ui-select ui-select--custom${badge ? ' has-badge' : ''}${className ? ' ' + className : ''}`}
    >
      {children}
    </select>
    <span className="ui-select-adorn" aria-hidden>
      {badge}
      <ChevronDown className="ui-icon--sm" />
    </span>
  </div>
);

/** Stacked label + value cell used in telemetry strips, mission summaries, and review metrics. */
export interface MetricProps {
  label: React.ReactNode;
  icon?: React.ReactNode;
  value: React.ReactNode;
  unit?: React.ReactNode;
  tone?: 'default' | 'ok' | 'warn' | 'crit' | 'stale' | 'accent';
  size?: 'sm' | 'md' | 'lg';
  mono?: boolean;
  valueTestId?: string;
  className?: string;
}

export const Metric: React.FC<MetricProps> = ({
  label,
  icon,
  value,
  unit,
  tone = 'default',
  size = 'md',
  mono = true,
  valueTestId,
  className = '',
}) => (
  <div className={`ui-metric ui-metric--${size}${className ? ' ' + className : ''}`}>
    <div className="ui-metric-label">{icon}{label}</div>
    <div
      className={`ui-metric-value${tone !== 'default' ? ' is-' + tone : ''}${mono ? ' mono' : ''}`}
      data-testid={valueTestId}
    >
      {value}
      {unit && <small>{unit}</small>}
    </div>
  </div>
);

/** Sidebar navigation button used in Settings. */
export const NavItem: React.FC<React.ButtonHTMLAttributes<HTMLButtonElement> & { icon?: React.ReactNode; active?: boolean }> = ({
  icon,
  active = false,
  className = '',
  children,
  ...rest
}) => (
  <button
    type="button"
    aria-current={active ? 'page' : undefined}
    className={`ui-nav-item${active ? ' is-active' : ''}${className ? ' ' + className : ''}`}
    {...rest}
  >
    {icon}
    <span>{children}</span>
  </button>
);

export const DroneOSUi = {
  Glass,
  ToolBar,
  Chip,
  Card,
  ProgressBar,
  Tile,
  StepBar,
  CheckRow,
  KeyValue,
  Section,
  Segments,
  UnitInput,
  SelectField,
  Metric,
  NavItem,
  StatusBadge,
  StatusDot,
  Badge,
  Button,
  HoldKillButton,
  Panel,
  SegmentedControl,
  FieldRow,
  EmptyState,
};
