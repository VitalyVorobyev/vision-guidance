import { useEffect, useMemo, useRef, useState } from "react";
import { type JsonSchema, SchemaValueForm, diffPaths, fieldAt, getAtPath, setAtPath } from "@vitavision/forms";
import { Badge, Button } from "@vitavision/ui";
import { api } from "../../api/client";
import {
  AS_LIST,
  type SettingsGroup,
  countIn,
  fieldMessages,
  hiddenFields,
  isHidden,
  limitRemarks,
  schemaFor,
  settingsGroups,
  unreadSettings,
  withDefaults,
  withoutDefaults,
} from "../../lib/allSettings";
import { errorMessages } from "../../lib/apiError";
import { useCellStore } from "../../store/useCellStore";
import { useEditorStore } from "../../store/useEditorStore";
import type { ConfigError, ScenarioConfig } from "../../types/api";
import { ErrorCallout } from "../ErrorCallout";
import type { SectionProps } from "./shared";

/** The schema is the same as long as the page is open. */
let loadedSchema: JsonSchema | null = null;

/** What the server answered, or why it did not; `retry` asks again. */
function useAnswer<T>(ask: () => Promise<T>, key: string, known: T | null = null) {
  const [answer, setAnswer] = useState<{ key: string; value: T | null; errors: string[] | null }>();
  const [tries, setTries] = useState(0);
  useEffect(() => {
    if (known) return;
    let current = true;
    ask().then(
      (value) => current && setAnswer({ key, value, errors: null }),
      (err: unknown) => current && setAnswer({ key, value: null, errors: errorMessages(err) }),
    );
    return () => {
      current = false;
    };
    // `key` stands for what `ask` asks for.
  }, [key, tries]);
  const mine = answer?.key === key ? answer : undefined;
  return {
    value: known ?? mine?.value ?? null,
    errors: mine?.errors ?? null,
    retry: () => {
      setAnswer(undefined);
      setTries((n) => n + 1);
    },
  };
}

/** Why the edit at `path` cannot become a part of the draft, or null. */
function refusedEdit(schema: JsonSchema, draft: ScenarioConfig, next: unknown, path: string): string | null {
  const value = getAtPath(next, path);
  if (typeof value === "number" && Math.abs(value) > Number.MAX_SAFE_INTEGER) {
    const kept = String(getAtPath(draft, path));
    return `The largest number this page keeps exactly is ${Number.MAX_SAFE_INTEGER}. The value is still ${kept}.`;
  }
  // The other sections of the Editor read the entries of a list.
  const isList = Array.isArray(getAtPath(draft, path)) && fieldAt(schema, path, schema, draft)?.schema.type === "array";
  if (isList && !Array.isArray(value)) return "This has to be a list in square brackets. The list in use is still the one before.";
  return null;
}

/** Whether the user leaves a number field empty; the form then writes a default, for a required one too. */
function isEmptied(field: EventTarget): boolean {
  return field instanceof HTMLInputElement && field.type === "number" && field.value === "" && !field.validity.badInput;
}

/**
 * `preset` for a comparison with `draft`: with the draft's name, which is no setting, and with an
 * absent value written as the draft writes it (`null` or no key).
 */
function comparable(preset: ScenarioConfig, draft: ScenarioConfig): unknown {
  let base = setAtPath(preset, "custom_title", draft.custom_title);
  for (const path of diffPaths(draft, base)) {
    const value = getAtPath(draft, path);
    if (value == null && getAtPath(base, path) == null) base = setAtPath(base, path, value);
  }
  return base;
}

/** Every setting that the run reads, in groups, against the values of the scenario it was made from. */
export function AllSettingsSection({
  draft: written,
  update,
  reset,
  source,
  problems,
  onUnread,
}: SectionProps & {
  /** Like `update`, for all settings at once: nothing of the configuration before comes back. */
  reset: (config: ScenarioConfig) => void;
  /** Changes when another configuration or cell is loaded: input that the form still holds goes with the one before. */
  source: string;
  problems: ConfigError[];
  /** The fields with an input that cannot be read, and so is not in the draft. */
  onUnread: (paths: string[]) => void;
}) {
  const cell = useCellStore((s) => s.selected);
  const isWithheld = useEditorStore((s) => Object.keys(s.withheld).length > 0);
  const schema = useAnswer(
    () => api.scenarioSchema().then((s) => (loadedSchema = s)),
    "schema",
    loadedSchema,
  );
  const preset = useAnswer(() => api.scenarioConfig(written.id, cell), `${written.id} ${cell?.name} ${cell?.content_hash}`);
  /** Groups that the user, or a problem in them, has opened or closed. */
  const [open, setOpen] = useState<Record<string, boolean>>({ run: true });
  /** Counts the resets: a field keeps a text that it could not read until the form is made anew. */
  const [resets, setResets] = useState(0);
  /** The fields of each group with an input that the form did not take. */
  const [held, setHeld] = useState<Record<string, string[]>>({});
  /** An input that this section did not take; its field shows the value in use again. */
  const [lastRefused, setRefused] = useState<{ source: string; path: string; text: string } | null>(null);
  const refused = lastRefused?.source === source ? lastRefused : null;
  const emptied = useRef(false);
  const unread = [...new Set([...Object.values(held).flat(), ...(refused ? [refused.path] : [])])].join("\n");
  useEffect(() => {
    onUnread(unread === "" ? [] : unread.split("\n"));
    return () => onUnread([]);
    // Only the fields count, not the function that hears of them.
  }, [unread]);

  const draft = useMemo(() => (schema.value ? withDefaults(schema.value, written) : written), [schema.value, written]);
  const baseline = useMemo(() => {
    if (!preset.value) return undefined;
    return comparable(schema.value ? withDefaults(schema.value, preset.value) : preset.value, draft);
  }, [schema.value, preset.value, draft]);

  if (schema.errors) {
    return (
      <ErrorCallout
        title="The list of settings could not be loaded"
        messages={schema.errors}
        actions={
          <Button size="sm" variant="secondary" onClick={schema.retry}>
            Try again
          </Button>
        }
      />
    );
  }
  if (!schema.value) return <p className="text-xs text-fg-muted">Loading the list of settings…</p>;

  const hidden = hiddenFields(schema.value, draft, problems);
  const messages = fieldMessages(schema.value, draft, hidden, problems);
  if (refused) messages[refused.path] = refused.text;
  const form = schemaFor(schema.value, draft);
  const changed = baseline ? diffPaths(draft, baseline) : [];
  const seen = changed.filter((path) => !isHidden(hidden, path));
  const groups = settingsGroups(schema.value).filter((g) => g.fields.some((path) => !hidden[path]));

  const change = (next: unknown) => {
    const edited = diffPaths(next, draft);
    for (const path of edited) {
      const value = getAtPath(draft, path);
      const text =
        emptied.current && typeof value === "number" && fieldAt(form, path, form, draft)?.required
          ? `This setting needs a number. The value in use is still ${value}.`
          : refusedEdit(form, draft, next, path);
      if (text) return setRefused({ source, path, text });
    }
    setRefused(null);
    update(() => withoutDefaults(schema.value!, written, preset.value, next));
  };

  return (
    <div
      className="flex flex-col gap-2"
      // Not in the capture phase: a browser lets React draw between the phases, which puts the old
      // text back before the field hears of the new one. A dom test does not show this.
      onInput={() => setRefused(null)}
      onBlurCapture={(e) => (emptied.current = isEmptied(e.target))}
      onBlur={() => (emptied.current = false)}
      onKeyDownCapture={(e) => (emptied.current = e.key === "Enter" && isEmptied(e.target))}
      onKeyDown={() => (emptied.current = false)}
    >
      <div className="flex items-start justify-between gap-2 text-xs text-fg-muted">
        <p>
          {baseline
            ? changed.length === 0
              ? `As in the scenario ${draft.id}.`
              : `${changed.length} ${changed.length === 1 ? "value differs" : "values differ"} from the scenario ${draft.id}.`
            : preset.errors
              ? `Changes are not marked: ${preset.errors.join(" ")}`
              : "Loading the values of the scenario…"}{" "}
          {unreadSettings(schema.value, draft).length > 0 &&
            "Settings that this kind of run does not read are not listed; the JSON section has them."}
        </p>
        {preset.errors ? (
          <Button size="sm" variant="secondary" onClick={preset.retry}>
            Try again
          </Button>
        ) : (
          <Button
            size="sm"
            variant="secondary"
            disabled={!baseline || (changed.length === 0 && unread === "" && !isWithheld)}
            onClick={() => {
              if (!baseline) return;
              setRefused(null);
              setResets((n) => n + 1);
              reset(withoutDefaults(schema.value!, written, preset.value, baseline));
            }}
          >
            Reset all
          </Button>
        )}
      </div>
      {groups.map((group) => (
        <Group
          key={group.id}
          group={group}
          problems={countIn(group, Object.keys(messages))}
          changes={countIn(group, seen)}
          open={open[group.id]}
          onOpen={(is) => setOpen((o) => ({ ...o, [group.id]: is }))}
        >
          <SchemaValueForm
            key={`${source} ${resets}`}
            schema={form}
            value={draft}
            onValueChange={change}
            onRefusedChange={(paths) => setHeld((h) => ({ ...h, [group.id]: paths }))}
            baseline={baseline}
            messages={messages}
            ui={{ fields: { ...AS_LIST, ...hidden, ...limitRemarks(draft), ...othersHidden(form, group), ...unframed(group) }, order: group.fields }}
          />
        </Group>
      ))}
    </div>
  );
}

/** The form of one group shows no setting of the others. */
function othersHidden(schema: JsonSchema, group: SettingsGroup) {
  const others = Object.keys(schema.properties ?? {}).filter((key) => !group.fields.includes(key));
  return Object.fromEntries(others.map((key) => [key, { hidden: true }]));
}

/** A block that is the whole group has its name in the heading of the group. */
function unframed(group: SettingsGroup) {
  return group.fields.length === 1 ? { [group.fields[0]!]: { frame: false } } : {};
}

function Group({
  group,
  problems,
  changes,
  open,
  onOpen,
  children,
}: {
  group: SettingsGroup;
  problems: number;
  changes: number;
  /** Undefined until it was opened or closed: then a problem in it opens it. */
  open: boolean | undefined;
  onOpen: (open: boolean) => void;
  children: React.ReactNode;
}) {
  const isOpen = open ?? problems > 0;
  return (
    <details open={isOpen} onToggle={(e) => onOpen(e.currentTarget.open)} className="rounded-panel border border-line">
      <summary className="flex cursor-pointer items-center gap-2 px-3 py-2 text-xs font-semibold text-fg focus-visible:outline-2 focus-visible:outline-signal">
        <span className="grow">{group.title}</span>
        {problems > 0 && <Badge tone="defect">{problems === 1 ? "1 problem" : `${problems} problems`}</Badge>}
        {changes > 0 && <Badge tone="neutral">{changes} changed</Badge>}
      </summary>
      {/* A closed group is not drawn: there are several hundred settings. */}
      {isOpen && <div className="border-t border-line p-3">{children}</div>}
    </details>
  );
}
