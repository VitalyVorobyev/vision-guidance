import { Tooltip } from "@vitavision/ui";
import { onRadioKeyDown, onRadioKeyDownFocusOnly, radioTabStop } from "../lib/radioKeys";

export interface ChoiceOption<T extends string> {
  value: T;
  label: string;
  note?: string;
  tooltip?: string;
  colorDot?: string;
  disabled?: boolean;
}

interface ChoiceGroupProps<T extends string> {
  value: T | "";
  options: readonly ChoiceOption<T>[];
  onValueChange: (value: T) => void;
  columns?: 2 | 3 | 4;
  ariaLabel: string;
  /**
   * `automatic` (the default): an arrow key chooses the option it moves to. `manual`: it only
   * moves the focus, and Space or Enter chooses; for choices that start work on the server.
   */
  activation?: "automatic" | "manual";
  className?: string;
}

/**
 * A choice among a few options, laid out in a grid or wrapping row, with per-option notes,
 * tooltips and disabling, which `SegmentedControl` of `@vitavision/ui` does not have.
 */
export function ChoiceGroup<T extends string>({
  value,
  options,
  onValueChange,
  columns,
  ariaLabel,
  activation = "automatic",
  className = "",
}: ChoiceGroupProps<T>) {
  const layoutCls =
    columns === 2
      ? "grid grid-cols-2 gap-1"
      : columns === 3
        ? "grid grid-cols-3 gap-1"
        : columns === 4
          ? "grid grid-cols-4 gap-1"
          : "flex flex-wrap gap-1";

  const tabStop = radioTabStop(options, value);

  return (
    <div
      role="radiogroup"
      aria-label={ariaLabel}
      onKeyDown={activation === "manual" ? onRadioKeyDownFocusOnly : onRadioKeyDown}
      className={`${layoutCls} ${className}`}
    >
      {options.map((opt) => {
        const active = value === opt.value;
        const btn = (
          <button
            key={opt.value}
            type="button"
            role="radio"
            aria-checked={active}
            tabIndex={opt.value === tabStop ? 0 : -1}
            disabled={opt.disabled}
            onClick={() => onValueChange(opt.value)}
            className={`inline-flex items-center justify-center gap-1 rounded-control border px-2 py-1 text-[11px] font-medium leading-tight transition-colors focus-visible:outline-2 focus-visible:outline-signal disabled:opacity-45 ${
              active
                ? "border-signal bg-signal text-white"
                : "border-line bg-ground/70 text-fg-muted hover:border-fg-muted/50 hover:text-fg"
            }`}
          >
            {opt.colorDot && (
              <span
                className="inline-block size-2 shrink-0 rounded-full border border-black/25"
                style={{ backgroundColor: opt.colorDot }}
              />
            )}
            <span className="truncate">{opt.label}</span>
            {opt.note && (
              <span
                className={`font-mono text-[10px] ${active ? "text-white/80" : "text-fg-muted/75"}`}
              >
                {opt.note}
              </span>
            )}
          </button>
        );
        return opt.tooltip ? (
          <Tooltip key={opt.value} content={opt.tooltip}>
            {btn}
          </Tooltip>
        ) : (
          btn
        );
      })}
    </div>
  );
}
