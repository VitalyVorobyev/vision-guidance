/**
 * Keyboard behaviour of a `role="radiogroup"` built from buttons, as native radios have it: one
 * tab stop for the group, and the arrow keys move to the next or previous enabled option.
 */

import type { KeyboardEvent } from "react";

/** The option an arrow key leads to from `current`, wrapping round; null for any other key. */
export function nextRadioIndex(key: string, current: number, count: number): number | null {
  if (current < 0 || count === 0) return null;
  if (key === "ArrowRight" || key === "ArrowDown") return (current + 1) % count;
  if (key === "ArrowLeft" || key === "ArrowUp") return (current - 1 + count) % count;
  return null;
}

/** The group's one tab stop: the chosen option, or the first enabled one. */
export function radioTabStop<T extends string>(
  options: readonly { value: T; disabled?: boolean }[],
  value: T | "",
): T | undefined {
  const enabled = options.filter((o) => !o.disabled);
  return (enabled.find((o) => o.value === value) ?? enabled[0])?.value;
}

/** `onKeyDown` of the group: focus the next option and choose it. */
export function onRadioKeyDown(event: KeyboardEvent<HTMLElement>): void {
  focusNextRadio(event)?.click();
}

/** `onKeyDown` of a group whose choice starts work: only move the focus; Space or Enter chooses. */
export function onRadioKeyDownFocusOnly(event: KeyboardEvent<HTMLElement>): void {
  focusNextRadio(event);
}

function focusNextRadio(event: KeyboardEvent<HTMLElement>): HTMLElement | null {
  const radios = [...event.currentTarget.querySelectorAll<HTMLElement>('[role="radio"]:not(:disabled)')];
  const next = nextRadioIndex(event.key, radios.indexOf(event.target as HTMLElement), radios.length);
  const radio = next === null ? undefined : radios[next];
  if (!radio) return null;
  event.preventDefault();
  radio.focus();
  return radio;
}
