import { useEffect, useState } from "react";
import { Field, Section } from "@vitavision/ui";
import { api } from "../../api/client";
import { taskOf } from "../../lib/runFamily";
import type { WorkpieceEntry } from "../../types/api";
import { ShapeThumbnail, workpieceGlyph } from "../WorkpieceGlyph";
import type { SectionProps } from "./shared";

/** Shown when the server cannot be asked: the compiled-in workpieces. */
const BUILTINS: WorkpieceEntry[] = [
  { id: "dome_fixture", title: "dome fixture", builtin: true },
  { id: "bead_snowflake", title: "bead snowflake", builtin: true },
  { id: "turned_housing", title: "turned housing", builtin: true },
];

/** The G7 workpiece: built-ins plus the server's local, uncommitted models. */
export function ObjectWorkpieceSection({ draft, update }: SectionProps) {
  const [entries, setEntries] = useState<WorkpieceEntry[]>(BUILTINS);
  useEffect(() => {
    let live = true;
    api
      .workpieces()
      .then((list) => live && list.length > 0 && setEntries(list))
      .catch(() => {});
    return () => {
      live = false;
    };
  }, []);

  const spec = taskOf(draft, "part_following");
  if (!spec) return null;
  const known = entries.some((e) => e.id === spec.asset);
  return (
    <Section title="3D Workpiece (G7)">
      <Field label="Workpiece">
        <div className="flex items-center gap-2">
          <ShapeThumbnail shape={workpieceGlyph(spec.asset)} className="h-6 w-9 shrink-0 text-fg" />
          <select
            aria-label="Workpiece"
            value={spec.asset}
            onChange={(e) => {
              const asset = e.target.value;
              update((c) => (c.task.kind === "part_following" ? { ...c, task: { ...c.task, asset } } : c));
            }}
            className="h-7 min-w-0 flex-1 rounded-control border border-line bg-ground px-2 text-xs text-fg focus:border-signal focus:outline-none"
          >
            {entries.map((e) => (
              <option key={e.id} value={e.id}>
                {e.builtin ? e.title : `${e.title} (local)`}
              </option>
            ))}
            {!known && <option value={spec.asset}>{`${spec.asset} (not on this server)`}</option>}
          </select>
        </div>
      </Field>
    </Section>
  );
}
