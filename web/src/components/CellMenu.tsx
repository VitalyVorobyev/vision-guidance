/** Choosing the robot cell, and what the Studio says about the choice. */

import { useState } from "react";
import { Badge, Button, Callout, Listbox, Popover, cn } from "@vitavision/ui";
import { AlertTriangle, RefreshCw } from "lucide-react";
import { cellKey, hasNotes, ownCell } from "../lib/cells";
import { useCellStanding, useCellStore } from "../store/useCellStore";
import { ownCellName, useGuidanceStore } from "../store/useGuidanceStore";
import type { CellInfo, CellNotes } from "../types/api";
import { ErrorCallout } from "./ErrorCallout";

/** The cell of a scenario that names `own`, once the list has arrived. */
const useOwnCell = (own: string | undefined) => useCellStore((s) => ownCell(s.list, own));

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
export const useOtherCell = (own: string | undefined) =>
  useCellStore((s) => s.selected !== null && cellKey(s.selected) !== cellKey(ownCell(s.list, own)?.id));

/** Shown before the click where the server only accepts the cell of the scenario, which names `own`. */
export function OwnCellOnly({
  what,
  own,
  className,
}: {
  what: string;
  own: string | undefined;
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
      {made ? `; the scenario is made for ${made.name}` : ""}.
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
  const made = useOwnCell(useGuidanceStore(ownCellName));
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
              description: made ? `now ${made.name}` : "a built-in cell",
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
  const made = useOwnCell(useGuidanceStore(ownCellName));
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
          className="flex max-w-56 shrink-0 items-center gap-1.5 rounded-control border border-line px-2 py-1 text-xs text-fg hover:bg-fg/5 focus-visible:outline-2 focus-visible:outline-signal"
          title="Choose the robot cell"
          aria-haspopup="dialog"
        >
          {standing.state !== "listed" && (
            <AlertTriangle className="size-3.5 shrink-0 text-amber-500" aria-label="Its file has changed" />
          )}
          <span className="font-mono text-[11px] text-fg-muted">Cell</span>
          <span className="truncate font-medium">{chosen?.name ?? made?.name ?? "built in"}</span>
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
