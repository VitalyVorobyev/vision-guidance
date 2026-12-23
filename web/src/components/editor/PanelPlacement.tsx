import { useState } from "react";
import { Button } from "@vitavision/ui";
import { useEditorStore } from "../../store/useEditorStore";
import type { PanelPlace, Surface3D } from "../../types/api";
import { ErrorCallout } from "../ErrorCallout";

const stands = (s: Surface3D): PanelPlace => ({ origin_world_m: s.origin_world_m, yaw_deg: s.yaw_deg ?? 0 });
const same = (a: PanelPlace, b: PanelPlace) =>
  a.yaw_deg === b.yaw_deg && a.origin_world_m.every((v, i) => v === b.origin_world_m[i]);

/** Without "-0.0". */
const oneDecimal = (v: number) => (Math.round(v * 10) / 10 + 0).toFixed(1);
function inWords({ origin_world_m, yaw_deg }: PanelPlace): string {
  const [x, y, z] = origin_world_m.map((v) => oneDecimal(v * 1000));
  return `X ${x}, Y ${y}, Z ${z} mm, yaw ${oneDecimal(yaw_deg)}°`;
}

/**
 * Where the panel stands in the world, and the way to its place on the table of the chosen cell.
 * The server says which place that is, and whether the panel is somewhere else.
 */
export function PanelPlacement({ surface, onMove }: { surface: Surface3D; onMove: (to: PanelPlace) => void }) {
  const preview = useEditorStore((s) => s.preview);
  const check = useEditorStore((s) => s.check.state);
  const [moved, setMoved] = useState<{ from: PanelPlace; to: PanelPlace } | null>(null);
  const now = stands(surface);
  // The preview is older than the draft until the server has answered.
  const place = check === "valid" || check === "checking" ? preview?.panel_place : undefined;

  return (
    <div className="flex flex-col gap-2 text-[11px] leading-snug">
      <p className="text-fg-muted">
        Panel in the world: <span className="font-mono text-fg">{inWords(now)}</span>
      </p>
      {place && !same(now, place) && (
        <ErrorCallout
          tone="warning"
          title="The panel is not at its place on the table of this cell"
          messages={[`In the cell ${preview!.cell.id.name} its place is ${inWords(place)}.`]}
          actions={
            <Button
              size="sm"
              variant="secondary"
              disabled={check !== "valid"}
              onClick={() => {
                setMoved({ from: now, to: place });
                onMove(place);
              }}
            >
              Put the panel on this table
            </Button>
          }
        />
      )}
      <p role="status" className="text-fg empty:hidden">
        {moved &&
          same(now, moved.to) &&
          `The panel was moved from ${inWords(moved.from)} to its place on this table. Nothing else was changed.`}
      </p>
    </div>
  );
}
