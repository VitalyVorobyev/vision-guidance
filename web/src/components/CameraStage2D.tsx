import { useMemo, useState } from "react";
import {
  ImageLayer,
  ImageStage,
  PointSet,
  PolylineSet,
  StageLayersMenu,
  StageReadout,
  StageToolbar,
  StageToolbarDivider,
  type PointSetItem,
  type PolylineSetItem,
  type StageView,
} from "@vitavision/stage2d";
import { Badge } from "@vitavision/ui";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";

const CAMERA_OPTIONS: ChoiceOption<"eih" | "ext">[] = [
  { value: "eih", label: "Eye-in-Hand (320×240)" },
  { value: "ext", label: "External (640×480)" },
];

export function CameraStage2D() {
  const activeCamera = useGuidanceStore((s) => s.activeCamera);
  const setActiveCamera = useGuidanceStore((s) => s.setActiveCamera);
  const frameData = useGuidanceStore((s) => s.frameData);
  const loadingFrame = useGuidanceStore((s) => s.loadingFrame);

  const [view, setView] = useState<StageView | null>(null);
  const [cursor, setCursor] = useState<{ x: number; y: number } | null>(null);
  const [showPrior, setShowPrior] = useState(true);
  const [showTracked, setShowTracked] = useState(true);
  const [showUncertainty, setShowUncertainty] = useState(true);
  const [showStations, setShowStations] = useState(true);

  const polylines: PolylineSetItem[] = useMemo(() => {
    if (!frameData) return [];
    const items: PolylineSetItem[] = [];
    for (const pl of frameData.overlay.polylines) {
      const isPrior = pl.label === "prior_arc" || pl.label === "raw_mask";
      const isUncertainty = pl.label === "uncertainty_2sigma";
      if (isPrior && !showPrior) continue;
      if (isUncertainty && !showUncertainty) continue;
      if (!isPrior && !isUncertainty && !showTracked) continue;
      const flat: number[] = [];
      for (const [u, v] of pl.points) {
        flat.push(u, v);
      }
      if (pl.closed && pl.points.length > 0) {
        flat.push(pl.points[0]![0], pl.points[0]![1]);
      }
      items.push({
        id: pl.label,
        points: flat,
        stroke: isPrior ? "#f59e0b" : isUncertainty ? "#f43f5e" : "#06b6d4",
      });
    }
    return items;
  }, [frameData, showPrior, showTracked, showUncertainty]);

  const stationPoints: PointSetItem[] = useMemo(() => {
    if (!frameData || !showStations) return [];
    return frameData.overlay.points.map((pt, idx) => ({
      id: `st_${idx}`,
      x: pt.u,
      y: pt.v,
      kind: pt.valid ? "circle" : "cross",
      color: pt.valid ? "#22c55e" : "#ef4444",
    }));
  }, [frameData, showStations]);

  return (
    <div className="flex h-full flex-col overflow-hidden bg-surface">
      <div className="flex shrink-0 items-center justify-between border-b border-line px-2.5 py-1.5">
        <ChoiceGroup
          ariaLabel="Camera view"
          value={activeCamera}
          options={CAMERA_OPTIONS}
          onValueChange={setActiveCamera}
        />
        <div className="flex items-center gap-1.5">
          {loadingFrame && <Badge tone="info">Syncing…</Badge>}
          {frameData && (
            <Badge tone="normal">
              {frameData.overlay.points.filter((p) => p.valid).length}/
              {frameData.overlay.points.length} calipers
            </Badge>
          )}
        </div>
      </div>

      <div className="relative min-h-0 flex-1 overflow-hidden bg-ground">
        {frameData ? (
          <ImageStage
            image={{ width: frameData.width, height: frameData.height }}
            view={view}
            onView={setView}
            onHover={setCursor}
            initialView="fit"
            toolbar={
              <StageToolbar>
                <StageToolbarDivider />
                <StageLayersMenu
                  layers={[
                    { id: "prior", label: "Prior / Mask", swatch: "#f59e0b", visible: showPrior },
                    { id: "tracked", label: "Tracked Edge", swatch: "#06b6d4", visible: showTracked },
                    {
                      id: "uncertainty",
                      label: "2σ Uncertainty",
                      swatch: "#f43f5e",
                      visible: showUncertainty,
                    },
                    {
                      id: "stations",
                      label: "Caliper Stations",
                      swatch: "#22c55e",
                      visible: showStations,
                    },
                  ]}
                  onVisibleChange={(id, vis) => {
                    if (id === "prior") setShowPrior(vis);
                    if (id === "tracked") setShowTracked(vis);
                    if (id === "uncertainty") setShowUncertainty(vis);
                    if (id === "stations") setShowStations(vis);
                  }}
                />
              </StageToolbar>
            }
            readout={
              <StageReadout
                cursor={cursor}
                extra={`${frameData.camera.toUpperCase()} · ${frameData.width}×${frameData.height}`}
              />
            }
            className="h-full w-full"
          >
            <ImageLayer
              src={`data:image/png;base64,${frameData.png_base64}`}
              alt={`${frameData.camera} camera frame`}
            />
            {polylines.length > 0 && <PolylineSet items={polylines} />}
            {stationPoints.length > 0 && <PointSet items={stationPoints} />}
          </ImageStage>
        ) : (
          <div className="grid h-full place-items-center text-xs text-fg-muted">
            Loading camera frame…
          </div>
        )}
      </div>
    </div>
  );
}
