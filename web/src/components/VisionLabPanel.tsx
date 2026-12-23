import { useCallback, useEffect, useMemo, useState, type MouseEvent } from "react";
import { Badge, Button, Table, type Column } from "@vitavision/ui";
import { Cpu, Play, RefreshCw, RotateCcw, ScanSearch, Sparkles } from "lucide-react";
import { api } from "../api/client";
import { L4VariantTransferView } from "./L4VariantTransferView";
import {
  collectSceneFamilies,
  filterL1Scenes,
  formatAcquisitionStatus,
  pickDefaultMethod,
  shortModelVersion,
  statusBadgeTone,
  toSvgPointsAttr,
  type SplitFilter,
} from "../lib/visionLab";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { BuiltInOnly, useOtherCell } from "./CellMenu";
import type {
  L1MethodInspection,
  L1SceneInspection,
  L1StudyCatalog,
  LiveProposeResponse,
  MlSidecarStatus,
} from "../types/api";

const LIVE_CMD = "VG_ML_DEVICE=mps uv run --project ml --extra learned vg-ml-server";

export function VisionLabPanel() {
  const loadExternalRun = useGuidanceStore((s) => s.loadExternalRun);
  const [labMode, setLabMode] = useState<"l1" | "l4">("l1");

  const [studies, setStudies] = useState<L1StudyCatalog[]>([]);
  const [selectedStudyId, setSelectedStudyId] = useState<string>("l1_clutter_lit");
  const [splitFilter, setSplitFilter] = useState<SplitFilter>("heldout");
  const [familyFilter, setFamilyFilter] = useState<string>("all");
  const [selectedSceneId, setSelectedSceneId] = useState<string>("l1_glare_04");

  const [inspection, setInspection] = useState<L1SceneInspection | null>(null);
  const [loadingScene, setLoadingScene] = useState(false);
  const [selectedMethodName, setSelectedMethodName] = useState<string>("sam2_click");

  const [showTruth, setShowTruth] = useState(true);
  const [showCoarse, setShowCoarse] = useState(true);
  const [showRefined, setShowRefined] = useState(true);
  const [showClick, setShowClick] = useState(true);

  const [mlStatus, setMlStatus] = useState<MlSidecarStatus | null>(null);
  const [probingMl, setProbingMl] = useState(false);
  const [liveBackend, setLiveBackend] = useState<string>("sam2");
  const [liveDevice, setLiveDevice] = useState<string>("mps");
  const [livePromptMode, setLivePromptMode] = useState<"click" | "text">("click");
  const [liveTextPrompt, setLiveTextPrompt] = useState<string>("");
  const [customClickPx, setCustomClickPx] = useState<[number, number] | null>(null);
  const [liveResult, setLiveResult] = useState<LiveProposeResponse | null>(null);
  const [runningLive, setRunningLive] = useState(false);
  const otherCell = useOtherCell();
  const [runningGuidance, setRunningGuidance] = useState(false);
  const [panelError, setPanelError] = useState<string | null>(null);

  const refreshMlStatus = useCallback(async () => {
    setProbingMl(true);
    try {
      const status = await api.mlStatus();
      setMlStatus(status);
      if (status.connected) {
        if (status.available_backends.includes("sam2")) {
          setLiveBackend((prev) => (status.available_backends.includes(prev) ? prev : "sam2"));
        } else if (status.available_backends.length > 0) {
          setLiveBackend(status.available_backends[0]!);
        }
        if (status.default_device === "cpu" || status.default_device === "mps") {
          setLiveDevice(status.default_device);
        }
      }
    } catch {
      setMlStatus(null);
    } finally {
      setProbingMl(false);
    }
  }, []);

  useEffect(() => {
    void refreshMlStatus();
    void api
      .learnedStudies()
      .then((list) => {
        setStudies(list);
        if (list.length > 0) {
          const initial = list.find((s) => s.study_id === "l1_clutter_lit") ?? list[0]!;
          setSelectedStudyId(initial.study_id);
          const firstHeldout =
            initial.scenes.find((s) => s.split === "heldout" && s.family === "glare") ??
            initial.scenes.find((s) => s.split === "heldout") ??
            initial.scenes[0];
          if (firstHeldout) setSelectedSceneId(firstHeldout.id);
        }
      })
      .catch((err) => setPanelError(err instanceof Error ? err.message : String(err)));
  }, [refreshMlStatus]);

  const activeStudy = useMemo(
    () => studies.find((s) => s.study_id === selectedStudyId) ?? studies[0] ?? null,
    [studies, selectedStudyId],
  );

  const families = useMemo(
    () => (activeStudy ? collectSceneFamilies(activeStudy.scenes) : ["all"]),
    [activeStudy],
  );

  const visibleScenes = useMemo(
    () => (activeStudy ? filterL1Scenes(activeStudy.scenes, splitFilter, familyFilter) : []),
    [activeStudy, splitFilter, familyFilter],
  );

  useEffect(() => {
    if (visibleScenes.length > 0 && !visibleScenes.some((s) => s.id === selectedSceneId)) {
      setSelectedSceneId(visibleScenes[0]!.id);
    }
  }, [visibleScenes, selectedSceneId]);

  useEffect(() => {
    if (!selectedStudyId || !selectedSceneId) return;
    let cancelled = false;
    setLoadingScene(true);
    setPanelError(null);
    setLiveResult(null);
    setCustomClickPx(null);
    void api
      .learnedScene(selectedStudyId, selectedSceneId)
      .then((data) => {
        if (cancelled) return;
        setInspection(data);
        setLiveTextPrompt(data.text_prompt);
        setSelectedMethodName((prev) =>
          data.methods.some((m) => m.method === prev) ? prev : pickDefaultMethod(data.methods),
        );
      })
      .catch((err) => {
        if (!cancelled) setPanelError(err instanceof Error ? err.message : String(err));
      })
      .finally(() => {
        if (!cancelled) setLoadingScene(false);
      });
    return () => {
      cancelled = true;
    };
  }, [selectedStudyId, selectedSceneId]);

  const allDisplayMethods = useMemo(() => {
    if (!inspection) return [];
    return liveResult ? [liveResult.inspection, ...inspection.methods] : inspection.methods;
  }, [inspection, liveResult]);

  const activeMethod = useMemo(
    () =>
      allDisplayMethods.find((m) => m.method === selectedMethodName) ??
      allDisplayMethods[0] ??
      null,
    [allDisplayMethods, selectedMethodName],
  );

  const effectiveClick = customClickPx ?? inspection?.operator_click_px ?? null;

  const handleImageClick = (e: MouseEvent<SVGSVGElement>) => {
    if (!inspection) return;
    const rect = e.currentTarget.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return;
    const u = ((e.clientX - rect.left) / rect.width) * inspection.width;
    const v = ((e.clientY - rect.top) / rect.height) * inspection.height;
    setCustomClickPx([Math.round(u * 10) / 10, Math.round(v * 10) / 10]);
    setLivePromptMode("click");
  };

  const handleRunLive = async () => {
    if (!inspection) return;
    setRunningLive(true);
    setPanelError(null);
    try {
      const useText = liveBackend === "sam3" && livePromptMode === "text";
      const resp = await api.learnedPropose({
        study: selectedStudyId,
        scene_id: inspection.scene_id,
        backend: liveBackend,
        device: liveDevice,
        label: liveTextPrompt || inspection.text_prompt,
        click_px: useText ? null : (effectiveClick ?? inspection.operator_click_px),
      });
      setLiveResult(resp);
      setSelectedMethodName(resp.inspection.method);
    } catch (err) {
      setPanelError(err instanceof Error ? err.message : String(err));
    } finally {
      setRunningLive(false);
    }
  };

  const handleFollowInStudio = async (method: L1MethodInspection) => {
    if (!inspection) return;
    setRunningGuidance(true);
    setPanelError(null);
    try {
      const req = method.proposal
        ? {
            study: selectedStudyId,
            scene_id: inspection.scene_id,
            proposal: method.proposal,
          }
        : {
            study: selectedStudyId,
            scene_id: inspection.scene_id,
            method: method.method,
          };
      const runResp = await api.runLearnedGuidance(req);
      loadExternalRun(runResp);
    } catch (err) {
      setPanelError(err instanceof Error ? err.message : String(err));
    } finally {
      setRunningGuidance(false);
    }
  };

  const columns: Column<L1MethodInspection>[] = useMemo(
    () => [
      {
        key: "method",
        header: "Method",
        cell: (r) => (
          <div className="flex items-center gap-1.5">
            <span className="font-mono text-[11px] font-medium text-ink">{r.method}</span>
            {r.is_learned && <Badge tone="info">NN</Badge>}
          </div>
        ),
      },
      {
        key: "status",
        header: "Result",
        cell: (r) => (
          <Badge tone={statusBadgeTone(r.status)}>{formatAcquisitionStatus(r.status)}</Badge>
        ),
      },
      {
        key: "rms",
        header: "RMS (mm)",
        numeric: true,
        cell: (r) => (r.rms_mm != null ? r.rms_mm.toFixed(3) : "—"),
      },
      {
        key: "p95",
        header: "p95 (mm)",
        numeric: true,
        cell: (r) => (r.p95_mm != null ? r.p95_mm.toFixed(3) : "—"),
      },
      {
        key: "model_ms",
        header: "NN ms",
        numeric: true,
        cell: (r) => (r.model_wall_ms != null ? r.model_wall_ms.toFixed(0) : "—"),
      },
      {
        key: "rust_ms",
        header: "Rust ms",
        numeric: true,
        cell: (r) => r.rust_wall_ms.toFixed(1),
      },
    ],
    [],
  );

  if (labMode === "l4") {
    return (
      <div className="flex h-full min-h-0 flex-col bg-ground">
        <div className="flex items-center justify-between border-b border-line bg-surface px-3 py-1.5">
          <div className="flex items-center gap-2">
            <ScanSearch className="size-4 text-accent" />
            <span className="text-xs font-semibold uppercase tracking-wide text-ink">
              Vision Lab
            </span>
          </div>
          <div className="flex gap-1">
            <button
              type="button"
              onClick={() => setLabMode("l1")}
              className="rounded bg-panel px-2.5 py-1 text-[11px] font-medium text-muted hover:text-ink"
            >
              L1 Acquisition (Tier B)
            </button>
            <button
              type="button"
              onClick={() => setLabMode("l4")}
              className="rounded bg-accent px-2.5 py-1 text-[11px] font-medium text-white"
            >
              L4 Variant Transfer (Tier C)
            </button>
          </div>
        </div>
        <L4VariantTransferView />
      </div>
    );
  }

  return (
    <div className="flex h-full min-h-0 flex-col bg-ground">
      <div className="flex items-center justify-between border-b border-line bg-surface px-3 py-1.5">
        <div className="flex items-center gap-2">
          <ScanSearch className="size-4 text-accent" />
          <span className="text-xs font-semibold uppercase tracking-wide text-ink">
            Vision Lab
          </span>
        </div>
        <div className="flex gap-1">
          <button
            type="button"
            onClick={() => setLabMode("l1")}
            className="rounded bg-accent px-2.5 py-1 text-[11px] font-medium text-white"
          >
            L1 Acquisition (Tier B)
          </button>
          <button
            type="button"
            onClick={() => setLabMode("l4")}
            className="rounded bg-panel px-2.5 py-1 text-[11px] font-medium text-muted hover:text-ink"
          >
            L4 Variant Transfer (Tier C)
          </button>
        </div>
      </div>
      <div className="grid min-h-0 flex-1 grid-cols-1 bg-ground lg:grid-cols-[270px_minmax(0,1fr)_430px]">
      {/* Left sidebar: study + scene browser */}
      <aside className="flex min-h-0 flex-col border-b border-line bg-surface lg:border-b-0 lg:border-r">
        <div className="space-y-2 border-b border-line p-3">
          <div className="flex items-center gap-2">
            <ScanSearch className="size-4 text-accent" />
            <h2 className="text-xs font-semibold uppercase tracking-wide text-ink">
              Vision Lab (L1 Priors)
            </h2>
          </div>

          <label className="block space-y-1">
            <span className="text-[11px] text-muted">Study Dataset</span>
            <select
              className="w-full rounded border border-line bg-panel px-2 py-1 text-xs text-ink"
              value={selectedStudyId}
              onChange={(e) => {
                setSelectedStudyId(e.target.value);
                setFamilyFilter("all");
              }}
            >
              {studies.map((s) => (
                <option key={s.study_id} value={s.study_id}>
                  {s.label}
                </option>
              ))}
            </select>
          </label>

          <div className="flex gap-1">
            {(["heldout", "dev", "all"] as const).map((sp) => (
              <button
                key={sp}
                type="button"
                onClick={() => setSplitFilter(sp)}
                className={`flex-1 rounded px-2 py-1 text-[11px] font-medium transition ${
                  splitFilter === sp
                    ? "bg-accent text-white"
                    : "bg-panel text-muted hover:text-ink"
                }`}
              >
                {sp}
              </button>
            ))}
          </div>

          <div className="flex flex-wrap gap-1">
            {families.map((fam) => (
              <button
                key={fam}
                type="button"
                onClick={() => setFamilyFilter(fam)}
                className={`rounded border px-2 py-0.5 text-[11px] transition ${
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
            {visibleScenes.map((s) => {
              const active = s.id === selectedSceneId;
              return (
                <button
                  key={s.id}
                  type="button"
                  onClick={() => setSelectedSceneId(s.id)}
                  className={`flex w-full items-center justify-between rounded px-2.5 py-1.5 text-left text-xs transition ${
                    active ? "bg-accent/15 text-ink ring-1 ring-accent" : "text-muted hover:bg-panel hover:text-ink"
                  }`}
                >
                  <span className="font-mono text-[11px]">{s.id}</span>
                  <span className="flex items-center gap-1">
                    <Badge tone="neutral">{s.target}</Badge>
                    <Badge tone={s.family === "glare" || s.family === "overlap" ? "warning" : "info"}>
                      {s.family}
                    </Badge>
                  </span>
                </button>
              );
            })}
          </div>
        </div>
      </aside>

      {/* Center viewport: image + interactive click + coarse vs refined SVG overlays */}
      <section className="flex min-h-0 flex-col border-b border-line bg-ground p-3 lg:border-b-0 lg:border-r">
        <div className="mb-2 flex flex-wrap items-center justify-between gap-2">
          <div className="flex flex-wrap items-center gap-2 text-xs">
            <span className="font-mono font-semibold text-ink">
              {inspection?.scene_id ?? "Loading…"}
            </span>
            {inspection && (
              <>
                <Badge tone="info">{inspection.split}</Badge>
                <Badge tone="neutral">{inspection.family}</Badge>
                <span className="text-muted">
                  Prompt: <code className="text-ink">&ldquo;{inspection.text_prompt}&rdquo;</code>
                </span>
              </>
            )}
          </div>

          <div className="flex flex-wrap items-center gap-3 text-[11px] text-muted">
            <label className="flex items-center gap-1">
              <input
                type="checkbox"
                checked={showCoarse}
                onChange={(e) => setShowCoarse(e.target.checked)}
              />
              <span className="text-amber-400">Coarse prior</span>
            </label>
            <label className="flex items-center gap-1">
              <input
                type="checkbox"
                checked={showRefined}
                onChange={(e) => setShowRefined(e.target.checked)}
              />
              <span className="text-cyan-400">Rust refined</span>
            </label>
            <label className="flex items-center gap-1">
              <input
                type="checkbox"
                checked={showTruth}
                onChange={(e) => setShowTruth(e.target.checked)}
              />
              <span className="text-emerald-400">Ground truth</span>
            </label>
            <label className="flex items-center gap-1">
              <input
                type="checkbox"
                checked={showClick}
                onChange={(e) => setShowClick(e.target.checked)}
              />
              <span className="text-rose-400">Click</span>
            </label>
          </div>
        </div>

        <div className="relative flex min-h-0 flex-1 items-center justify-center overflow-hidden rounded border border-line bg-black/80 p-2">
          {inspection ? (
            <div className="relative max-h-full max-w-full aspect-[4/3]">
              <img
                src={`data:image/png;base64,${inspection.png_base64}`}
                alt={inspection.scene_id}
                className="h-full w-full select-none object-contain"
              />
              <svg
                viewBox={`0 0 ${inspection.width} ${inspection.height}`}
                onClick={handleImageClick}
                className="absolute inset-0 h-full w-full cursor-crosshair"
              >
                {showTruth && inspection.true_boundary_px.length > 2 && (
                  <polygon
                    points={toSvgPointsAttr(inspection.true_boundary_px)}
                    fill="none"
                    stroke="#10b981"
                    strokeWidth={1.6}
                    strokeDasharray="5 3"
                  />
                )}
                {showCoarse && activeMethod && activeMethod.coarse_boundary_px.length > 2 && (
                  <polygon
                    points={toSvgPointsAttr(activeMethod.coarse_boundary_px)}
                    fill="rgba(245, 158, 11, 0.08)"
                    stroke="#f59e0b"
                    strokeWidth={1.8}
                    strokeDasharray="4 3"
                  />
                )}
                {showRefined && activeMethod && activeMethod.refined_boundary_px.length > 2 && (
                  <polygon
                    points={toSvgPointsAttr(activeMethod.refined_boundary_px)}
                    fill="none"
                    stroke="#06b6d4"
                    strokeWidth={2.0}
                  />
                )}
                {showClick && effectiveClick && (
                  <g>
                    <circle
                      cx={effectiveClick[0]}
                      cy={effectiveClick[1]}
                      r={6}
                      fill="none"
                      stroke="#fb7185"
                      strokeWidth={1.8}
                    />
                    <line
                      x1={effectiveClick[0] - 9}
                      y1={effectiveClick[1]}
                      x2={effectiveClick[0] + 9}
                      y2={effectiveClick[1]}
                      stroke="#fb7185"
                      strokeWidth={1.5}
                    />
                    <line
                      x1={effectiveClick[0]}
                      y1={effectiveClick[1] - 9}
                      x2={effectiveClick[0]}
                      y2={effectiveClick[1] + 9}
                      stroke="#fb7185"
                      strokeWidth={1.5}
                    />
                  </g>
                )}
                {showClick && activeMethod?.selected_point_px && (
                  <circle
                    cx={activeMethod.selected_point_px[0]}
                    cy={activeMethod.selected_point_px[1]}
                    r={5}
                    fill="#a855f7"
                    stroke="#ffffff"
                    strokeWidth={1.2}
                  />
                )}
              </svg>
            </div>
          ) : (
            <div className="text-xs text-muted">
              {loadingScene ? "Rendering scene and priors…" : "Select a scene from the left."}
            </div>
          )}
        </div>

        <div className="mt-2 flex flex-wrap items-center justify-between gap-2 text-[11px] text-muted">
          <span>
            Click anywhere on the image to place a custom operator prompt{" "}
            {effectiveClick ? `(${effectiveClick[0].toFixed(1)}, ${effectiveClick[1].toFixed(1)} px)` : ""}
            {customClickPx ? " [custom]" : " [scene default]"}
          </span>
          {customClickPx && (
            <Button size="sm" variant="ghost" onClick={() => setCustomClickPx(null)}>
              <RotateCcw className="mr-1 size-3" />
              Reset click
            </Button>
          )}
        </div>
      </section>

      {/* Right panel: method comparison + closed-loop handoff + live ML bridge */}
      <aside className="flex min-h-0 flex-col overflow-y-auto bg-surface p-3">
        {panelError && (
          <div className="mb-3 rounded border border-red-500/40 bg-red-500/10 px-2.5 py-2 text-xs text-red-300">
            {panelError}
          </div>
        )}

        {activeMethod && (
          <div className="mb-3 rounded border border-line bg-panel p-2.5">
            <div className="flex items-start justify-between gap-2">
              <div>
                <div className="flex items-center gap-1.5">
                  <span className="font-mono text-xs font-semibold text-ink">
                    {activeMethod.method}
                  </span>
                  <Badge tone={statusBadgeTone(activeMethod.status)}>
                    {formatAcquisitionStatus(activeMethod.status)}
                  </Badge>
                </div>
                <div className="mt-1 text-[11px] text-muted">
                  Model: <span className="font-mono text-ink">{shortModelVersion(activeMethod.model_version)}</span>
                </div>
                <div className="text-[11px] text-muted">
                  Licence: <span className="text-ink">{activeMethod.license}</span> · Input:{" "}
                  <span className="text-ink">{activeMethod.operator_input}</span>
                </div>
              </div>
              <Button
                size="sm"
                variant="primary"
                disabled={runningGuidance || otherCell || !activeMethod.proposal}
                onClick={() => void handleFollowInStudio(activeMethod)}
                title={
                  activeMethod.proposal
                    ? "Run closed-loop contour following initialized from this proposal"
                    : "No coarse prior polygon returned for closed-loop handoff"
                }
              >
                <Play className="mr-1 size-3" />
                {runningGuidance ? "Running…" : "Follow in Studio"}
              </Button>
            </div>
            <BuiltInOnly what="A run from this proposal" className="mt-2" />
          </div>
        )}

        <div className="mb-3">
          <div className="mb-1.5 flex items-center justify-between">
            <h3 className="text-xs font-semibold uppercase tracking-wide text-ink">
              Classical vs. Neural Priors
            </h3>
            <span className="text-[11px] text-muted">Tier B · 2.0 mm gate</span>
          </div>
          <div className="overflow-x-auto rounded border border-line">
            <Table
              columns={columns}
              rows={allDisplayMethods}
              rowKey={(r) => r.method}
              isRowActive={(r) => r.method === activeMethod?.method}
              onRowClick={(r) => setSelectedMethodName(r.method)}
            />
          </div>
        </div>

        {/* Live ML Sidecar Bridge */}
        <div className="rounded border border-line bg-panel p-3">
          <div className="mb-2 flex items-center justify-between gap-2">
            <div className="flex items-center gap-1.5">
              <Sparkles className="size-4 text-accent" />
              <h3 className="text-xs font-semibold uppercase tracking-wide text-ink">
                Live ML Sidecar
              </h3>
            </div>
            <div className="flex items-center gap-1.5">
              <Badge tone={mlStatus?.connected ? "normal" : "neutral"}>
                {mlStatus?.connected ? "Connected" : "Offline"}
              </Badge>
              <Button size="sm" variant="ghost" onClick={() => void refreshMlStatus()} disabled={probingMl}>
                <RefreshCw className={`size-3 ${probingMl ? "animate-spin" : ""}`} />
              </Button>
            </div>
          </div>

          {!mlStatus?.connected ? (
            <div className="space-y-1.5 text-[11px] text-muted">
              <p>
                Frozen priors above replay deterministically without Python. To run live neural
                inference on your MacBook/GPU, start the local sidecar:
              </p>
              <pre className="overflow-x-auto rounded border border-line bg-ground p-2 font-mono text-[10px] text-ink">
                {LIVE_CMD}
              </pre>
            </div>
          ) : (
            <div className="space-y-2.5 text-xs">
              <div className="grid grid-cols-2 gap-2">
                <label className="space-y-1">
                  <span className="text-[11px] text-muted">Backend</span>
                  <select
                    className="w-full rounded border border-line bg-ground px-2 py-1 text-xs text-ink"
                    value={liveBackend}
                    onChange={(e) => setLiveBackend(e.target.value)}
                  >
                    {mlStatus.available_backends.map((b) => (
                      <option key={b} value={b}>
                        {b}
                      </option>
                    ))}
                  </select>
                </label>

                <label className="space-y-1">
                  <span className="text-[11px] text-muted">Device</span>
                  <select
                    className="w-full rounded border border-line bg-ground px-2 py-1 text-xs text-ink"
                    value={liveDevice}
                    onChange={(e) => setLiveDevice(e.target.value)}
                  >
                    <option value="mps">mps (Apple GPU)</option>
                    <option value="cpu">cpu</option>
                  </select>
                </label>
              </div>

              {liveBackend === "sam3" && (
                <div className="space-y-1.5">
                  <div className="flex gap-1">
                    {(["click", "text"] as const).map((m) => (
                      <button
                        key={m}
                        type="button"
                        onClick={() => setLivePromptMode(m)}
                        className={`flex-1 rounded px-2 py-1 text-[11px] font-medium ${
                          livePromptMode === m
                            ? "bg-accent text-white"
                            : "bg-ground text-muted hover:text-ink"
                        }`}
                      >
                        SAM 3 {m}
                      </button>
                    ))}
                  </div>
                  {livePromptMode === "text" && (
                    <input
                      type="text"
                      value={liveTextPrompt}
                      onChange={(e) => setLiveTextPrompt(e.target.value)}
                      placeholder="Text prompt (e.g. C-shaped object)"
                      className="w-full rounded border border-line bg-ground px-2 py-1 text-xs text-ink"
                    />
                  )}
                </div>
              )}

              <div className="flex items-center justify-between gap-2">
                <span className="flex items-center gap-1 text-[11px] text-muted">
                  <Cpu className="size-3" />
                  {mlStatus.learned_available ? "torch + transformers ready" : "numpy baseline only"}
                </span>
                <Button
                  size="sm"
                  variant="primary"
                  disabled={runningLive || !inspection}
                  onClick={() => void handleRunLive()}
                >
                  {runningLive ? "Inferring…" : "Run Live Model"}
                </Button>
              </div>

              {liveResult && (
                <div className="rounded border border-accent/40 bg-accent/10 p-2 text-[11px]">
                  <div className="flex items-center justify-between">
                    <span className="font-mono font-semibold text-ink">
                      {liveResult.inspection.method}
                    </span>
                    <Badge tone={statusBadgeTone(liveResult.inspection.status)}>
                      {formatAcquisitionStatus(liveResult.inspection.status)}
                    </Badge>
                  </div>
                  <div className="mt-1 text-muted">
                    RMS:{" "}
                    <span className="font-mono text-ink">
                      {liveResult.inspection.rms_mm != null
                        ? `${liveResult.inspection.rms_mm.toFixed(3)} mm`
                        : "—"}
                    </span>{" "}
                    · NN:{" "}
                    <span className="font-mono text-ink">
                      {liveResult.proposal.wall_ms.toFixed(0)} ms
                    </span>
                  </div>
                </div>
              )}
            </div>
          )}
        </div>
      </aside>
      </div>
    </div>
  );
}
