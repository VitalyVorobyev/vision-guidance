/** Choosing the robot cell, and what the Studio says about the choice. */

import { useState } from "react";
import { Badge, Button, Callout, Listbox, Popover, cn } from "@vitavision/ui";
import { AlertTriangle, RefreshCw } from "lucide-react";
import { cellKey, hasNotes, otherCellText, ownCell } from "../lib/cells";
import { useCellStanding, useCellStore } from "../store/useCellStore";
import { useEditorStore } from "../store/useEditorStore";
import { ownCellName, useGuidanceStore, useStaleReason } from "../store/useGuidanceStore";
import type { CellInfo, CellNotes } from "../types/api";
import { ErrorCallout } from "./ErrorCallout";

/** The cell of a scenario that names `own`, once the list has arrived. */
const useOwnCell = (own: string | null | undefined) => useCellStore((s) => ownCell(s.list, own));

/** The cell that the scenario of the workspace on screen names, null for the bench; undefined without a scenario. */
function useNamedCell(): string | null | undefined {
  const tab = useGuidanceStore((s) => s.workspaceTab);
  const ofRun = useGuidanceStore((s) => ownCellName(s) ?? null);
  const ofDraft = useEditorStore((s) => s.draft && (s.draft.cell ?? null));
  const hasDraft = useEditorStore((s) => s.draft !== null);
  if (tab === "editor") return hasDraft ? ofDraft : undefined;
  return tab === "vision" ? undefined : ofRun;
}

/** Whether the workspace on screen runs several scenarios, each of which can name another cell. */
const useSeveralScenarios = () => useGuidanceStore((s) => s.workspaceTab === "compare" || s.workspaceTab === "mc");

function UseOwnCell() {
  const select = useCellStore((s) => s.select);
  return (
    <Button size="sm" variant="secondary" onClick={() => select(null)}>
      Use the cell of the scenario
    </Button>
  );
}

/** The file of the chosen cell is not what it was; nothing is said while it is. */
export function CellNotice({ className }: { className?: string | undefined }) {
  const standing = useCellStanding();
  const chosen = useCellStore((s) => s.selected);
  const select = useCellStore((s) => s.select);
  if (!chosen || standing.state === "listed") return null;
  const kept = "Your choice is still the version from before.";
  switch (standing.state) {
    case "changed":
      return (
        <ErrorCallout
          tone="warning"
          title={`The file of the cell ${chosen.name} has changed`}
          messages={[kept]}
          className={className}
          actions={
            <Button size="sm" variant="secondary" onClick={() => select(standing.now)}>
              Use the new version
            </Button>
          }
        />
      );
    case "unusable":
      return (
        <ErrorCallout
          tone="warning"
          title={`The file of the cell ${chosen.name} has changed and cannot be used now`}
          messages={[...standing.now.problems, kept]}
          className={className}
          actions={<UseOwnCell />}
        />
      );
    case "gone":
      return (
        <ErrorCallout
          tone="warning"
          title={`The cell ${chosen.name} is no longer in the list of the server`}
          messages={[kept]}
          className={className}
          actions={<UseOwnCell />}
        />
      );
  }
}

/**
 * What the server says about runs or a preview in their cell. What a reader of the result has to
 * know is shown at once; the list of all unused fields opens on demand.
 */
export function CellNotesList({ notes, runs = "this run" }: { notes: CellNotes; runs?: string }) {
  const n = notes.unused.length;
  return (
    <div className="flex flex-col gap-1.5 text-xs leading-snug break-words">
      {notes.mismatch.length + notes.ignored.length > 0 && (
        <ul className="flex flex-col gap-1 text-fg">
          {[...notes.mismatch, ...notes.ignored].map((text) => (
            <li key={text}>{text}</li>
          ))}
        </ul>
      )}
      {n > 0 && (
        <details className="text-fg-muted">
          <summary className="cursor-pointer rounded-control focus-visible:outline-2 focus-visible:outline-signal">
            {n} {n === 1 ? "entry" : "entries"} of the cell file not used in {runs}
          </summary>
          <p className="mt-1 text-[11px]">An entry stands for everything below it.</p>
          <ul className="mt-1 flex list-disc flex-col gap-0.5 pl-4 font-mono text-[11px]">
            {notes.unused.map((field) => (
              <li key={field}>{field}</li>
            ))}
          </ul>
        </details>
      )}
    </div>
  );
}

/** The same with a frame of its own, where there is no section to put it in. */
export function CellNotesCallout({
  name,
  className,
  ...list
}: {
  name: string | undefined;
  notes: CellNotes;
  runs?: string;
  className?: string | undefined;
}) {
  if (!hasNotes(list.notes)) return null;
  return (
    <Callout tone="info" title={`About the cell ${name ?? ""}`} className={cn("text-xs", className)}>
      <CellNotesList {...list} />
    </Callout>
  );
}

/** True while another cell is chosen than the one of a scenario that names `own`. */
export const useOtherCell = (own: string | null | undefined) =>
  useCellStore((s) => s.selected !== null && cellKey(s.selected) !== cellKey(ownCell(s.list, own)?.id));

/** What to say if another cell is chosen than the one that a scenario is made for, which names `named`. */
export const useOtherCellText = (named: string | null | undefined) =>
  useCellStore((s) => otherCellText(s.list, s.selected, named));

/** The next run is not made in the cell that its scenario is made for. */
export function NotItsCell({ isShownWithRun, className }: { isShownWithRun: boolean; className?: string }) {
  const chosen = useCellStore((s) => s.selected);
  const text = useOtherCellText(useGuidanceStore(ownCellName));
  const stale = useStaleReason();
  const running = useGuidanceStore((s) => s.running);
  // The run on screen has the note of the server.
  const isSaid = isShownWithRun && !stale && !running;
  if (!chosen || !text || isSaid) return null;
  return (
    <Callout
      tone="warning"
      title={`The next run is made in the cell ${chosen.name}`}
      className={cn("text-xs", className)}
      actions={<UseOwnCell />}
    >
      {text}
    </Callout>
  );
}

/** Shown before the click where the server only accepts the cell of the scenario, which names `own`. */
export function OwnCellOnly({
  what,
  own,
  className,
}: {
  what: string;
  own: string | null | undefined;
  className?: string | undefined;
}) {
  const chosen = useCellStore((s) => s.selected);
  const isOther = useOtherCell(own);
  const made = useOwnCell(own);
  if (!chosen || !isOther) return null;
  return (
    <Callout
      tone="info"
      title={`${what} can only use the cell of the scenario`}
      className={className}
      actions={<UseOwnCell />}
    >
      The chosen cell is {chosen.name}
      {made?.name === chosen.name
        ? ", but with other content than the built-in cell of the scenario"
        : made
          ? `; the scenario is made for ${made.name}`
          : ""}
      .
    </Callout>
  );
}

function NotUsable({ cell }: { cell: CellInfo }) {
  return (
    <li className="border-t border-line px-2 py-1.5">
      <div className="flex items-center justify-between gap-2 text-xs">
        <span className="min-w-0 font-medium break-words text-fg">{cell.name}</span>
        {cell.state === "invalid" ? (
          <Badge tone="defect">Errors in the file</Badge>
        ) : (
          <Badge tone="warning">Not supported</Badge>
        )}
      </div>
      <ul className="mt-1 list-disc pl-4 text-[11px] leading-snug break-words text-fg-muted">
        {cell.problems.map((p, i) => (
          <li key={i}>{p}</li>
        ))}
      </ul>
    </li>
  );
}

function CellList({ onChosen }: { onChosen: () => void }) {
  const { list, loadingList, listError, loadList, selected, select } = useCellStore();
  const named = useNamedCell();
  const made = useOwnCell(named);
  const several = useSeveralScenarios();
  const ready = list?.cells.filter((c) => c.id !== null) ?? [];
  const others = list?.cells.filter((c) => c.id === null) ?? [];
  return (
    <div className="flex flex-col gap-2">
      {listError && <ErrorCallout title="The list of cells could not be loaded" messages={listError} />}
      <CellNotice />
      {ready.length > 0 && (
        <Listbox
          aria-label="Robot cells"
          autoFocus
          value={cellKey(selected)}
          options={[
            {
              value: cellKey(null),
              label: "As the scenario says",
              description: several ? "each run in the cell of its scenario" : made ? `now ${made.name}` : "a built-in cell",
            },
            ...ready.map((c) => ({
              value: cellKey(c.id),
              label: c.name,
              description: `${c.robot ?? "Robot"} · ${c.built_in ? "built in" : "file in the cell folder"}`,
            })),
          ]}
          onValueChange={(key) => {
            select(ready.find((c) => cellKey(c.id) === key)?.id ?? null);
            onChosen();
          }}
        />
      )}
      {named && !several && (
        <p className="px-2 text-[11px] leading-snug text-fg">
          The scenario is made for the cell {named}. Its limits may not fit in another one.
        </p>
      )}
      {ready.flatMap((c) =>
        (c.notes ?? []).map((n) => (
          <p key={`${c.name}: ${n}`} className="px-2 text-[11px] leading-snug break-words text-fg-muted">
            <span className="font-medium text-fg">{c.name}</span>: {n}.
          </p>
        )),
      )}
      {list?.notes.map((n) => (
        <p key={n} className="text-[11px] text-fg-muted">
          {n}
        </p>
      ))}
      {others.length > 0 && (
        <section aria-label="Cells that cannot be used">
          <h3 className="px-2 pb-1 text-[11px] font-medium text-fg-muted">Cannot be used</h3>
          <ul>
            {others.map((c) => (
              <NotUsable key={c.name} cell={c} />
            ))}
          </ul>
        </section>
      )}
      <div className="flex border-t border-line pt-1">
        <Button size="sm" variant="ghost" onClick={() => void loadList()}>
          <RefreshCw className={`size-3.5 ${loadingList ? "animate-spin" : ""}`} />
          Read the cell folder again
        </Button>
      </div>
    </div>
  );
}

/** Header button naming the chosen cell; opens the list. */
export function CellButton() {
  const [open, setOpen] = useState(false);
  const chosen = useCellStore((s) => s.selected);
  const named = useNamedCell();
  const made = useOwnCell(named);
  const several = useSeveralScenarios();
  const isOther = useOtherCellText(named) !== undefined && named !== undefined && !several;
  const loadList = useCellStore((s) => s.loadList);
  const standing = useCellStanding();
  return (
    <Popover
      aria-label="Robot cells"
      open={open}
      onOpenChange={(o) => {
        setOpen(o);
        // The files may have changed since the last look.
        if (o) void loadList();
      }}
      className="max-h-[70vh] w-[min(24rem,calc(100vw-1rem))] overflow-y-auto"
      trigger={
        <button
          type="button"
          className="flex max-w-72 shrink-0 items-center gap-1.5 rounded-control border border-line px-2 py-1 text-xs text-fg hover:bg-fg/5 focus-visible:outline-2 focus-visible:outline-signal"
          title="Choose the robot cell"
          aria-haspopup="dialog"
        >
          {standing.state !== "listed" && (
            <AlertTriangle className="size-3.5 shrink-0 text-amber-500" aria-label="Its file has changed" />
          )}
          {standing.state === "listed" && isOther && (
            <AlertTriangle className="size-3.5 shrink-0 text-amber-500" aria-label="Not the cell of the scenario" />
          )}
          <span className="shrink-0 font-mono text-[11px] text-fg-muted">{chosen ? "Chosen cell" : "Cell"}</span>
          <span className="truncate font-medium">
            {chosen?.name ?? (several ? "of each scenario" : (made?.name ?? "built in"))}
          </span>
          <span className="text-fg-muted" aria-hidden>
            ▾
          </span>
        </button>
      }
    >
      <CellList onChosen={() => setOpen(false)} />
    </Popover>
  );
}
