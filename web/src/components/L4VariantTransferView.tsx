import { useEffect, useMemo, useState } from "react";
import { Badge, Button, Table, type Column } from "@vitavision/ui";
import { Play } from "lucide-react";
import { api } from "../api/client";
import {
  filterL4Scenes,
  keypointErrorStroke,
  pickDefaultL4Method,
  shortModelVersion,
  toSvgPointsAttr,
  type SplitFilter,
} from "../lib/visionLab";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { BuiltInOnly, useOtherCell } from "./CellMenu";
import type {
  L4LayerSweepPoint,
  L4MethodInspection,
  L4MethodSummary,
  L4SceneInspection,
  L4StudyCatalog,
} from "../types/api";

const L4_FAMILIES = [
  "all",
  "aspect_stretch",
  "feature_mod",
  "appearance_shift",
  "clutter_variant",
] as const;

function DevLayerSweepChart({ points }: { points: L4LayerSweepPoint[] }) {
  if (points.length === 0) return null;
  const w = 380;
  const h = 135;
  const padL = 34;
  const padR = 14;
  const padT = 12;
  const padB = 24;

  const layers = Array.from(new Set(points.map((p) => p.layer_index))).sort((a, b) => a - b);
  const minL = layers[0] ?? 4;
  const maxL = layers[layers.length - 1] ?? 12;
  const maxErr = Math.max(...points.map((p) => p.dev_raw_err_mm), 12);

  const sx = (l: number) =>
    padL + ((l - minL) / Math.max(1, maxL - minL)) * (w - padL - padR);
  const sy = (err: number) =>
    padT + (1 - err / (maxErr * 1.08)) * (h - padT - padB);

  const families = Array.from(new Set(points.map((p) => p.model_family)));
  const colors: Record<string, string> = {
    "PE-Core-S/16": "#f59e0b",
    "DINOv3 ViT-S/16": "#38bdf8",
  };

  return (
    <div className="rounded border border-line bg-panel p-2">
      <div className="mb-1 flex items-center justify-between text-[11px]">
        <span className="font-semibold text-ink">
          Dev Layer Sweep (LIT-002): Intermediate vs Final
        </span>
        <span className="flex items-center gap-2 text-[10px] text-muted">
          {families.map((fam) => (
            <span key={fam} className="flex items-center gap-1">
              <span
                className="inline-block size-2 rounded-full"
                style={{ backgroundColor: colors[fam] ?? "#10b981" }}
              />
              {fam}
            </span>
          ))}
        </span>
      </div>
      <svg viewBox={`0 0 ${w} ${h}`} className="w-full select-none">
        {[0, 10, 20].map((v) =>
          v <= maxErr * 1.05 ? (
            <g key={v}>
              <line
                x1={padL}
                y1={sy(v)}
                x2={w - padR}
                y2={sy(v)}
                stroke="currentColor"
                strokeOpacity={0.14}
              />
              <text x={padL - 4} y={sy(v) + 3} textAnchor="end" fontSize={8} fill="#94a3b8">
                {v}
              </text>
            </g>
          ) : null,
        )}
        {layers.map((l) => (
          <text key={l} x={sx(l)} y={h - 6} textAnchor="middle" fontSize={8} fill="#94a3b8">
            L{l}
          </text>
        ))}
        {families.map((fam) => {
          const pts = points
            .filter((p) => p.model_family === fam)
            .sort((a, b) => a.layer_index - b.layer_index);
          const col = colors[fam] ?? "#10b981";
          return (
            <g key={fam}>
              <polyline
                fill="none"
                stroke={col}
                strokeWidth={2}
                points={pts.map((p) => `${sx(p.layer_index)},${sy(p.dev_raw_err_mm)}`).join(" ")}
              />
              {pts.map((p) => (
                <circle
                  key={`${fam}-${p.layer_index}`}
                  cx={sx(p.layer_index)}
                  cy={sy(p.dev_raw_err_mm)}
                  r={p.is_selected ? 4.5 : 2.8}
                  fill={p.is_selected ? "#10b981" : col}
                  stroke="#0f172a"
                  strokeWidth={1}
                />
              ))}
            </g>
          );
        })}
      </svg>
    </div>
  );
}

export function L4VariantTransferView() {
  const loadExternalRun = useGuidanceStore((s) => s.loadExternalRun);

  const [catalog, setCatalog] = useState<L4StudyCatalog | null>(null);
  const [splitFilter, setSplitFilter] = useState<SplitFilter>("heldout");
  const [familyFilter, setFamilyFilter] = useState<string>("all");
  const [selectedSceneId, setSelectedSceneId] = useState<string>("l4_aspect_stretch_02");
  const [inspection, setInspection] = useState<L4SceneInspection | null>(null);
  const [selectedMethod, setSelectedMethod] = useState<string>("dinov3_vits16_interm");
  const [showCoarse, setShowCoarse] = useState(true);
  const [showSnapped, setShowSnapped] = useState(true);
  const [showTruth, setShowTruth] = useState(true);
  const [loading, setLoading] = useState(false);
  const otherCell = useOtherCell();
  const [runningG6, setRunningG6] = useState(false);
  const [errMsg, setErrMsg] = useState<string | null>(null);

  useEffect(() => {
    void api
      .l4Catalog()
      .then((c) => {
        setCatalog(c);
        const first = c.scenes.find((s) => s.split === "heldout") ?? c.scenes[0];
        if (first) setSelectedSceneId(first.id);
      })
      .catch((e) => setErrMsg(e instanceof Error ? e.message : String(e)));
  }, []);

  const visibleScenes = useMemo(
    () => (catalog ? filterL4Scenes(catalog.scenes, splitFilter, familyFilter) : []),
    [catalog, splitFilter, familyFilter],
  );

  useEffect(() => {
    if (visibleScenes.length > 0 && !visibleScenes.some((s) => s.id === selectedSceneId)) {
      setSelectedSceneId(visibleScenes[0]!.id);
    }
  }, [visibleScenes, selectedSceneId]);

  useEffect(() => {
    if (!selectedSceneId) return;
    let cancelled = false;
    setLoading(true);
    setErrMsg(null);
    void api
      .l4Scene(selectedSceneId)
      .then((data) => {
        if (cancelled) return;
        setInspection(data);
        setSelectedMethod((prev) =>
          data.methods.some((m) => m.method === prev) ? prev : pickDefaultL4Method(data.methods),
        );
      })
      .catch((e) => {
        if (!cancelled) setErrMsg(e instanceof Error ? e.message : String(e));
      })
      .finally(() => {
        if (!cancelled) setLoading(false);
      });
    return () => {
      cancelled = true;
    };
  }, [selectedSceneId]);

  const activeRow = useMemo(
    () => inspection?.methods.find((m) => m.method === selectedMethod) ?? inspection?.methods[0] ?? null,
    [inspection, selectedMethod],
  );

  const handleRunG6 = async () => {
    if (!inspection || !activeRow) return;
    setRunningG6(true);
    setErrMsg(null);
    try {
      const resp = await api.runL4Guidance(inspection.scene_id, activeRow.method);
      loadExternalRun(resp);
    } catch (e) {
      setErrMsg(e instanceof Error ? e.message : String(e));
    } finally {
      setRunningG6(false);
    }
  };

  const sceneCols: Column<L4MethodInspection>[] = useMemo(
    () => [
      {
        key: "method",
        header: "Method",
        cell: (r) => (
          <div className="flex items-center gap-1.5">
            <span className="font-mono text-[11px] font-medium text-ink">{r.method}</span>
            {r.layer_index != null && <Badge tone="info">L{r.layer_index}</Badge>}
          </div>
        ),
      },
      {
        key: "raw",
        header: "Raw (mm)",
        numeric: true,
        cell: (r) => (r.mean_raw_err_mm != null ? r.mean_raw_err_mm.toFixed(2) : "—"),
      },
      {
        key: "snap",
        header: "Snap (mm)",
        numeric: true,
        cell: (r) => (r.mean_snapped_err_mm != null ? r.mean_snapped_err_mm.toFixed(2) : "—"),
      },
      {
        key: "wrong",
        header: "Wrong %",
        numeric: true,
        cell: (r) => `${r.wrong_feature_pct.toFixed(1)}%`,
      },
    ],
    [],
  );

  const heldoutCols: Column<L4MethodSummary>[] = useMemo(
    () => [
      {
        key: "method",
        header: "Method",
        cell: (r) => (
          <span className="font-mono text-[10px]">
            {r.method}
            {r.layer_index != null ? ` (L${r.layer_index})` : ""}
          </span>
        ),
      },
      {
        key: "raw",
        header: "Raw",
        numeric: true,
        cell: (r) => (r.mean_raw_err_mm != null ? r.mean_raw_err_mm.toFixed(2) : "—"),
      },
      {
        key: "snap",
        header: "Snap",
        numeric: true,
        cell: (r) => (r.mean_snapped_err_mm != null ? r.mean_snapped_err_mm.toFixed(2) : "—"),
      },
      {
        key: "wrong",
        header: "Wrong",
        numeric: true,
        cell: (r) => `${r.mean_wrong_feature_pct.toFixed(1)}%`,
      },
      {
        key: "cmp",
        header: "W/L (p)",
        numeric: true,
        cell: (r) =>
          r.vs_classical_wins != null && r.sign_test_p_value != null
            ? `${r.vs_classical_wins}/${r.vs_classical_losses} (${r.sign_test_p_value.toFixed(3)})`
            : "base",
      },
    ],
    [],
  );

  return (
    <div className="grid min-h-0 flex-1 grid-cols-1 bg-ground lg:grid-cols-[270px_minmax(0,1fr)_430px]">
      {/* Left sidebar: L4 Tier C variant selector */}
      <aside className="flex min-h-0 flex-col border-b border-line bg-surface lg:border-b-0 lg:border-r">
        <div className="space-y-2 border-b border-line p-3">
          <div className="flex items-center justify-between">
            <span className="text-xs font-semibold text-ink">L4 Tier C Variants (Cycles)</span>
            <Badge tone="info">C</Badge>
          </div>
          <div className="flex gap-1">
            {(["heldout", "dev", "all"] as const).map((sp) => (
              <button
                key={sp}
                type="button"
                onClick={() => setSplitFilter(sp)}
                className={`flex-1 rounded px-2 py-1 text-[11px] font-medium transition ${
                  splitFilter === sp ? "bg-accent text-white" : "bg-panel text-muted hover:text-ink"
                }`}
              >
                {sp}
              </button>
            ))}
          </div>
          <div className="flex flex-wrap gap-1">
            {L4_FAMILIES.map((fam) => (
              <button
                key={fam}
                type="button"
                onClick={() => setFamilyFilter(fam)}
                className={`rounded border px-2 py-0.5 text-[10px] transition ${
                  familyFilter === fam
                    ? "border-accent bg-accent/15 text-ink"
                    : "border-line bg-panel text-muted hover:text-ink"
                }`}
              >
                {fam}
              </button>
            ))}
          </div>
        </div>
        <div className="min-h-0 flex-1 overflow-y-auto p-2">
          <div className="space-y-1">
            {visibleScenes.map((s) => (
              <button
                key={s.id}
                type="button"
                onClick={() => setSelectedSceneId(s.id)}
                className={`flex w-full items-center justify-between rounded px-2.5 py-1.5 text-left text-xs transition ${
                  s.id === selectedSceneId
                    ? "bg-accent/15 text-ink ring-1 ring-accent"
                    : "text-muted hover:bg-panel hover:text-ink"
                }`}
              >
                <span className="truncate font-mono text-[11px]">{s.id}</span>
                <Badge tone={s.split === "heldout" ? "normal" : "info"}>{s.split}</Badge>
              </button>
            ))}
          </div>
        </div>
      </aside>

      {/* Center: Reference Part A vs Tier C Variant B */}
      <section className="flex min-h-0 flex-col border-b border-line bg-ground p-3 lg:border-b-0 lg:border-r">
        <div className="mb-2 flex flex-wrap items-center justify-between gap-2 text-xs">
          <div className="flex items-center gap-2">
            <span className="font-mono font-semibold text-ink">{inspection?.scene_id ?? "Loading…"}</span>
            {inspection && (
              <>
                <Badge tone="info">{inspection.split}</Badge>
                <Badge tone="neutral">{inspection.family}</Badge>
              </>
            )}
          </div>
          <div className="flex items-center gap-3 text-[11px] text-muted">
            <label className="flex items-center gap-1">
              <input type="checkbox" checked={showCoarse} onChange={(e) => setShowCoarse(e.target.checked)} />
              <span className="text-amber-400">Coarse</span>
            </label>
            <label className="flex items-center gap-1">
              <input type="checkbox" checked={showSnapped} onChange={(e) => setShowSnapped(e.target.checked)} />
              <span className="text-emerald-400">Snapped</span>
            </label>
            <label className="flex items-center gap-1">
              <input type="checkbox" checked={showTruth} onChange={(e) => setShowTruth(e.target.checked)} />
              <span className="text-sky-400">Truth</span>
            </label>
          </div>
        </div>

        <div className="grid min-h-0 flex-1 grid-cols-1 gap-3 md:grid-cols-2">
          {/* Reference Teach Part A */}
          <div className="flex min-h-0 flex-col rounded border border-line bg-black p-2">
            <div className="mb-1 flex items-center justify-between text-[11px] text-muted">
              <span>Reference Teach Part (`ref_00`)</span>
              <span className="font-mono">16 keypoints</span>
            </div>
            <div className="relative flex min-h-0 flex-1 items-center justify-center">
              {catalog && (
                <svg
                  viewBox={`0 0 ${catalog.reference.width} ${catalog.reference.height}`}
                  className="max-h-full max-w-full rounded"
                >
                  <image
                    href={api.l4ImageUrl(catalog.reference.image_path)}
                    width={catalog.reference.width}
                    height={catalog.reference.height}
                  />
                  <polygon
                    points={toSvgPointsAttr(catalog.reference.keypoints_px)}
                    fill="none"
                    stroke="#38bdf8"
                    strokeWidth={1.3}
                    strokeOpacity={0.7}
                  />
                  {catalog.reference.keypoints_px.map(([u, v], idx) => (
                    <circle key={idx} cx={u} cy={v} r={2.3} fill="#38bdf8" stroke="#0f172a" strokeWidth={0.6} />
                  ))}
                </svg>
              )}
            </div>
          </div>

          {/* Target Variant B */}
          <div className="flex min-h-0 flex-col rounded border border-line bg-black p-2">
            <div className="mb-1 flex items-center justify-between text-[11px] text-muted">
              <span>Tier C Variant (`{activeRow?.method ?? "—"}`)</span>
              <span className="font-mono">
                {activeRow?.mean_snapped_err_mm != null
                  ? `snap ${activeRow.mean_snapped_err_mm.toFixed(2)} mm · wrong ${activeRow.wrong_feature_pct.toFixed(1)}%`
                  : "n/a"}
              </span>
            </div>
            <div className="relative flex min-h-0 flex-1 items-center justify-center">
              {inspection && (
                <svg
                  viewBox={`0 0 ${inspection.width} ${inspection.height}`}
                  className="max-h-full max-w-full rounded"
                >
                  <image
                    href={api.l4ImageUrl(inspection.variant_image_path)}
                    width={inspection.width}
                    height={inspection.height}
                  />
                  {showTruth && (
                    <>
                      <polygon
                        points={toSvgPointsAttr(inspection.true_outer_boundary_px)}
                        fill="none"
                        stroke="#38bdf8"
                        strokeWidth={1.0}
                        strokeDasharray="3 2"
                        strokeOpacity={0.6}
                      />
                      {inspection.true_keypoints_px.map(([u, v], idx) => (
                        <circle key={`gt-${idx}`} cx={u} cy={v} r={1.8} fill="#38bdf8" fillOpacity={0.85} />
                      ))}
                    </>
                  )}
                  {showCoarse && activeRow && activeRow.coarse_keypoints_px.length > 0 && (
                    <>
                      <polygon
                        points={toSvgPointsAttr(activeRow.coarse_keypoints_px)}
                        fill="none"
                        stroke="#f59e0b"
                        strokeWidth={1.1}
                        strokeDasharray="2 2"
                        strokeOpacity={0.75}
                      />
                      {activeRow.coarse_keypoints_px.map(([u, v], idx) => (
                        <circle key={`raw-${idx}`} cx={u} cy={v} r={1.8} fill="#f59e0b" />
                      ))}
                    </>
                  )}
                  {showSnapped && activeRow && activeRow.snapped_keypoints_px.length > 0 && (
                    <>
                      <polygon
                        points={toSvgPointsAttr(activeRow.snapped_keypoints_px)}
                        fill="none"
                        stroke="#10b981"
                        strokeWidth={1.4}
                        strokeOpacity={0.9}
                      />
                      {activeRow.snapped_keypoints_px.map(([u, v], idx) => (
                        <circle
                          key={`snap-${idx}`}
                          cx={u}
                          cy={v}
                          r={2.5}
                          fill={keypointErrorStroke(activeRow.per_keypoint_err_mm[idx])}
                          stroke="#0f172a"
                          strokeWidth={0.7}
                        />
                      ))}
                    </>
                  )}
                </svg>
              )}
              {loading && (
                <div className="absolute inset-0 flex items-center justify-center bg-black/50 text-xs text-muted">
                  Loading Tier C frame…
                </div>
              )}
            </div>
          </div>
        </div>
        {errMsg && (
          <div className="mt-2 rounded border border-red-500/40 bg-red-500/10 px-2.5 py-1.5 text-xs text-red-300">
            {errMsg}
          </div>
        )}
      </section>

      {/* Right inspector: Scene scores, G6 handoff, Layer Sweep chart, Heldout table */}
      <aside className="flex min-h-0 flex-col gap-3 overflow-y-auto bg-surface p-3">
        <div>
          <div className="mb-1.5 flex items-center justify-between">
            <span className="text-xs font-semibold text-ink">Scene Method Scores</span>
            {activeRow && (
              <span className="font-mono text-[10px] text-muted">
                {shortModelVersion(activeRow.model_version)}
              </span>
            )}
          </div>
          <Table
            columns={sceneCols}
            rows={inspection?.methods ?? []}
            rowKey={(r) => r.method}
            isRowActive={(r) => r.method === activeRow?.method}
            onRowClick={(r) => setSelectedMethod(r.method)}
          />
          {activeRow && (
            <div className="mt-2 flex items-center justify-between gap-2">
              <div className="text-[11px] text-muted">
                Wrong threshold: <code className="text-ink">&gt; 3.5 mm</code>
              </div>
              <Button
                variant="primary"
                onClick={() => void handleRunG6()}
                disabled={runningG6 || otherCell || activeRow.snapped_keypoints_px.length < 4}
              >
                <Play className="size-3.5" />
                {runningG6 ? "Running G6…" : "Run G6 in Studio"}
              </Button>
            </div>
          )}
          <BuiltInOnly what="A G6 run" className="mt-2" />
        </div>

        {catalog && <DevLayerSweepChart points={catalog.dev_layer_sweep} />}

        {catalog && (
          <div>
            <div className="mb-1.5 flex items-center justify-between">
              <span className="text-xs font-semibold text-ink">
                Held-Out Summary (`N = 16`)
              </span>
              <span className="text-[10px] text-muted">Tier C Blender Cycles</span>
            </div>
            <Table
              columns={heldoutCols}
              rows={catalog.summaries}
              rowKey={(r) => r.method}
            />
          </div>
        )}
      </aside>
    </div>
  );
}
