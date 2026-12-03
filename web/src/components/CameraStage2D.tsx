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
  const runData = useGuidanceStore((s) => s.runData);
  const loadingFrame = useGuidanceStore((s) => s.loadingFrame);

  const [view, setView] = useState<StageView | null>(null);
  const [cursor, setCursor] = useState<{ x: number; y: number } | null>(null);
  const [showPrior, setShowPrior] = useState(true);
  const [showRefined, setShowRefined] = useState(true);
  const [showOffset, setShowOffset] = useState(true);
  const [showUncertainty, setShowUncertainty] = useState(true);
  const [showStations, setShowStations] = useState(true);

  const polylines: PolylineSetItem[] = useMemo(() => {
    if (!frameData) return [];
    const items: PolylineSetItem[] = [];
    for (const pl of frameData.overlay.polylines) {
      const isPrior =
        pl.label === "semantic_prior" || pl.label === "prior_arc" || pl.label === "raw_mask";
      const isOffset = pl.label === "offset_contour" || pl.label === "target";
      const isUncertainty = pl.label === "uncertainty_2sigma";
      const isRefined = !isPrior && !isOffset && !isUncertainty;

      if (isPrior && !showPrior) continue;
      if (isOffset && !showOffset) continue;
      if (isUncertainty && !showUncertainty) continue;
      if (isRefined && !showRefined) continue;

      const flat: number[] = [];
      for (const [u, v] of pl.points) {
        flat.push(u, v);
      }
      if (pl.closed && pl.points.length > 0) {
        flat.push(pl.points[0]![0], pl.points[0]![1]);
      }
      const stroke = isPrior
        ? "#f59e0b"
        : isOffset
          ? "#10b981"
          : isUncertainty
            ? "#f43f5e"
            : "#22d3ee";
      items.push({
        id: pl.label,
        points: flat,
        stroke,
        ...(isPrior ? { dash: [5, 4] } : {}),
      });
    }
    return items;
  }, [frameData, showPrior, showRefined, showOffset, showUncertainty]);

  const stationPoints: PointSetItem[] = useMemo(() => {
    if (!frameData || !showStations) return [];
    return frameData.overlay.points.map((pt, idx) => ({
      id: `st_${idx}`,
      x: pt.u,
      y: pt.v,
      kind: pt.valid ? "circle" : "cross",
      color: pt.valid ? "#84cc16" : "#ef4444",
    }));
  }, [frameData, showStations]);

  const provenance = runData?.log.summary.prior_provenance;

  return (
    <div className="flex h-full flex-col overflow-hidden bg-surface">
      <div className="flex shrink-0 flex-wrap items-center justify-between gap-1.5 border-b border-line px-2.5 py-1.5">
        <ChoiceGroup
          ariaLabel="Camera view"
          value={activeCamera}
          options={CAMERA_OPTIONS}
          onValueChange={setActiveCamera}
        />
        <div className="flex items-center gap-1.5">
          {provenance && (
            <span title={provenance}>
              <Badge tone="info">
                Prior: {provenance.split("·")[0]?.trim() ?? provenance}
              </Badge>
            </span>
          )}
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
                    { id: "prior", label: "Semantic Prior", swatch: "#f59e0b", visible: showPrior },
                    {
                      id: "refined",
                      label: "Subpixel Refined",
                      swatch: "#22d3ee",
                      visible: showRefined,
                    },
                    { id: "offset", label: "Metric Offset", swatch: "#10b981", visible: showOffset },
                    {
                      id: "uncertainty",
                      label: "2σ Uncertainty",
                      swatch: "#f43f5e",
                      visible: showUncertainty,
                    },
                    {
                      id: "stations",
                      label: "Calipers",
                      swatch: "#84cc16",
                      visible: showStations,
                    },
                  ]}
                  onVisibleChange={(id, vis) => {
                    if (id === "prior") setShowPrior(vis);
                    if (id === "refined") setShowRefined(vis);
                    if (id === "offset") setShowOffset(vis);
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
