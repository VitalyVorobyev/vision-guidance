import { useEffect, useState } from "react";
import { Toaster, TooltipProvider, initTheme } from "@vitavision/ui";
import {
  AppShell,
  NavRail,
  NavRailItem,
  SplitPane,
  StatusBar,
} from "@vitavision/workbench";
import { Activity, ChartScatter, Eye, GitCompare, ScanSearch, SlidersHorizontal } from "lucide-react";
import { CameraStage2D } from "./components/CameraStage2D";
import { CompareWorkspace } from "./components/CompareWorkspace";
import { DemoBar } from "./components/DemoBar";
import { MonteCarloPanel } from "./components/MonteCarloPanel";
import { EditorBoundary } from "./components/EditorBoundary";
import { Inspector } from "./components/Inspector";
import { LiveBudgetBar } from "./components/LiveBudgetBar";
import { ScenarioEditor } from "./components/ScenarioEditor";
import { SweepPanel } from "./components/SweepPanel";
import { VisionLabPanel } from "./components/VisionLabPanel";
import { TRANSPORT_H, TimelineDock } from "./components/TimelineDock";
import { Toolbar } from "./components/Toolbar";
import { Viewport3D } from "./components/Viewport3D";
import { PresentView } from "./components/PresentView";
import { DEMO } from "./lib/demo";
import { measuredStats } from "./lib/objectFollow";
import { parsePresent } from "./lib/present";
import { FEATURED } from "./lib/scenarioBrowser";
import { usePlaybackClock } from "./lib/usePlaybackClock";
import { checkSelectedCell } from "./store/useCellStore";
import { useGuidanceStore, useStaleReason, type WorkspaceTab } from "./store/useGuidanceStore";
import { STALE_TEXT } from "./lib/stale";
import { familyFlags, runFamily } from "./lib/runFamily";
import { OWN, runName, scenarioText } from "./lib/runName";
import { runPassed, seedText, trackingCoverage, verdictText } from "./lib/runModel";
import type { ShownRun } from "./types/api";

const DOCK_KEY = "vision-guidance-dock-h";
const DOCK_DEFAULT = 340;

/** 3D scene and camera side by side, the timeline dock (transport + plots) underneath. */
function StudioMain() {
  const [dockH, setDockH] = useState<number>(() => {
    const saved = Number(window.localStorage.getItem(DOCK_KEY));
    // Default: ~38% of the window so short screens keep room for the views. On a phone the two
    // views need all of it.
    const fallback = window.innerWidth < 768 ? TRANSPORT_H : Math.max(240, Math.min(DOCK_DEFAULT, Math.round(window.innerHeight * 0.38)));
    return Number.isFinite(saved) && saved >= TRANSPORT_H ? saved : fallback;
  });
  const open = dockH > TRANSPORT_H + 8;
  const [lastOpen, setLastOpen] = useState(() => Math.max(dockH, 240));

  const resize = (h: number) => {
    setDockH(h);
    if (h > TRANSPORT_H + 8) {
      setLastOpen(h);
      window.localStorage.setItem(DOCK_KEY, String(Math.round(h)));
    }
  };

  return (
    <div className="flex h-full flex-col bg-ground">
      <LiveBudgetBar />
      <div className="min-h-0 flex-1">
      <SplitPane
        orientation="vertical"
        sizedPane="end"
        size={dockH}
        onSizeChange={resize}
        minSize={TRANSPORT_H}
        maxSize="75%"
        aria-label="Resize timeline dock"
      >
        <div className="grid h-full min-h-0 grid-cols-1 grid-rows-2 gap-px bg-line md:grid-cols-2 md:grid-rows-1">
          <div className="min-h-0 min-w-0 overflow-hidden">
            <Viewport3D />
          </div>
          <div className="min-h-0 min-w-0 overflow-hidden">
            <CameraStage2D />
          </div>
        </div>
        <TimelineDock open={open} onToggleOpen={() => resize(open ? TRANSPORT_H : lastOpen)} />
      </SplitPane>
      </div>
    </div>
  );
}

/** Read once: presentation mode and its first run come from the URL. */
const PRESENT = parsePresent(window.location.search);

/** The error to the goal pose at the last step. */
function finalPoseError(run: ShownRun | null) {
  const error = run?.log.steps[run.log.steps.length - 1]?.error;
  return [
    { label: "Pos err", value: error?.pose_pos_mm != null ? `${error.pose_pos_mm.toFixed(2)} mm` : undefined },
    { label: "Rot err", value: error?.pose_rot_deg != null ? `${error.pose_rot_deg.toFixed(2)}°` : undefined },
  ];
}

/** The name of a run in the status bar: one line that does not shrink, so it has a width of its own. */
function ScenarioName({ run }: { run: ShownRun }) {
  const { name, from } = runName(run, scenarioText(run));
  if (!from) return name;
  return (
    <span className="flex max-w-60 gap-2 2xl:max-w-84" title={`${name} (${from})`}>
      <span className="min-w-0 shrink truncate 2xl:max-w-[55%] 2xl:shrink-0">{name}</span>
      <span className="shrink-0">{OWN}</span>
      <span className="truncate text-fg-muted max-2xl:hidden">{from}</span>
    </span>
  );
}

const DEMO_STATUS = [{ label: "Simulated", value: "the images are drawn by a program, no camera took them" }];

export function App() {
  const init = useGuidanceStore((s) => s.init);
  const workspaceTab = useGuidanceStore((s) => s.workspaceTab);
  const setWorkspaceTab = useGuidanceStore((s) => s.setWorkspaceTab);
  const runData = useGuidanceStore((s) => s.runData);
  const stepIndex = useGuidanceStore((s) => s.stepIndex);
  const stale = useStaleReason();

  usePlaybackClock();

  useEffect(() => {
    initTheme();
    if (DEMO) window.__vgStore = useGuidanceStore; // for scripts/check-demo.mjs
    void init(
      PRESENT.present
        ? { scenario: PRESENT.scenario, shape: PRESENT.shape, seed: PRESENT.seed, skipCompare: true }
        : DEMO
          ? { scenario: PRESENT.scenario ?? FEATURED[0], skipCompare: true }
          : undefined,
    );
  }, [init]);

  // Cell files are edited in another window: look again when the user comes back.
  useEffect(() => {
    window.addEventListener("focus", checkSelectedCell);
    return () => window.removeEventListener("focus", checkSelectedCell);
  }, []);

  const live = useGuidanceStore((s) => s.live);
  // A streaming run has no verdict yet: its summary is an empty placeholder.
  const streaming = live != null && live.status !== "done";
  const summary = streaming ? undefined : runData?.log.summary;
  const current = runData?.log.steps[stepIndex];

  const mainSurface =
    workspaceTab === "studio" ? (
      <StudioMain />
    ) : workspaceTab === "vision" ? (
      <VisionLabPanel />
    ) : workspaceTab === "editor" ? (
      <EditorBoundary>
        <ScenarioEditor />
      </EditorBoundary>
    ) : workspaceTab === "compare" ? (
      <CompareWorkspace />
    ) : workspaceTab === "mc" ? (
      <MonteCarloPanel />
    ) : (
      <SweepPanel />
    );

  const statusStart = [
    { label: "Scenario", value: runData && <ScenarioName run={runData} /> },
    { label: "Cell", value: runData?.log.cell?.name },
    { label: "Fidelity", value: runData?.log.fidelity },
    { label: "Seed", value: runData ? seedText(runData.log.seed) : undefined },
    {
      label: "Run",
      value: runData
        ? streaming
          ? live.status === "stopped" ? "live (stopped)" : "live"
          : stale ? STALE_TEXT[stale].short : runData.program_note ? "saved run" : "up to date"
        : undefined,
    },
  ];

  const pr = runData?.pose_reach;
  const of = streaming ? undefined : runData?.object_follow;
  const follow = measuredStats(of?.follow);
  const estimate = measuredStats(of?.estimate);
  const coveragePct = runData && summary ? trackingCoverage(runData) : undefined;
  const coverage = summary && (coveragePct != null ? `${coveragePct.toFixed(1)}%` : "—");
  const statusEnd = of
    ? [
        { label: "Gate", value: summary && verdictText(summary) },
        // G8 guides the tool to a pose: its final error, not a steady follow RMS.
        of.static_guide
          ? {
              label: "Final tool",
              value: `${of.static_guide.final_tool_mm.toFixed(2)} mm · ${of.static_guide.final_tool_deg.toFixed(2)}°`,
            }
          : { label: "Follow RMS", value: follow ? `${follow.rms_mm.toFixed(2)} mm · ${follow.rms_deg.toFixed(2)}°` : "—" },
        { label: "Estimate RMS", value: estimate ? `${estimate.rms_mm.toFixed(2)} mm` : "—" },
        { label: "Lock-on", value: of.lock_time_s != null ? `${of.lock_time_s.toFixed(2)} s` : "never" },
        { label: "t_sim", value: current ? `${current.sim_time_s.toFixed(2)} s` : undefined },
      ]
    : pr
    ? [
        { label: "Gate", value: runPassed(runData!) ? "pass" : "fail" },
        { label: "Pos err", value: `${pr.metrics.final_pos_err_mm.toFixed(2)} mm` },
        { label: "Rot err", value: `${pr.metrics.final_rot_err_deg.toFixed(2)}°` },
        {
          label: "Converged",
          value:
            pr.metrics.time_to_converge_s != null
              ? `${pr.metrics.time_to_converge_s.toFixed(2)} s`
              : "never",
        },
      ]
    : familyFlags(runFamily(runData)).cameraPath
    ? [
        // Without a report, as in a saved log, only what the last step holds: this run follows no contour.
        { label: "Gate", value: summary && verdictText(summary) },
        ...(streaming ? [] : finalPoseError(runData)),
        { label: "Coverage", value: coverage },
        { label: "t_sim", value: current ? `${current.sim_time_s.toFixed(2)} s` : undefined },
      ]
    : [
    { label: "Gate", value: summary && verdictText(summary) },
    {
      label: "CT RMS",
      value: summary?.cross_track_rms_mm != null ? `${summary.cross_track_rms_mm.toFixed(3)} mm` : undefined,
    },
    {
      label: "Yaw RMS",
      value: summary?.yaw_rms_deg != null ? `${summary.yaw_rms_deg.toFixed(2)}°` : undefined,
    },
    {
      label: "Coverage",
      value: coverage,
    },
    {
      label: "t_sim",
      value: current ? `${current.sim_time_s.toFixed(2)} s` : undefined,
    },
  ];

  if (PRESENT.present) return <PresentView shape={PRESENT.shape} short={PRESENT.shortCaption} />;

  return (
    <TooltipProvider>
      <AppShell
        storageKey="vision-guidance-shell-v2"
        rightSize={{ defaultSize: 360, minSize: 300, maxSize: 560, collapsible: true }}
        rightLabel="Inspector"
        header={DEMO ? <DemoBar /> : <Toolbar />}
        rail={DEMO ? undefined : (
          <NavRail
            value={workspaceTab}
            onValueChange={(v) => setWorkspaceTab(v as WorkspaceTab)}
          >
            <NavRailItem value="studio" label="Studio" icon={<Eye className="size-4" />} />
            <NavRailItem
              value="vision"
              label="Vision Lab"
              icon={<ScanSearch className="size-4" />}
            />
            <NavRailItem
              value="editor"
              label="Editor"
              icon={<SlidersHorizontal className="size-4" />}
            />
            <NavRailItem
              value="compare"
              label="Compare"
              icon={<GitCompare className="size-4" />}
            />
            <NavRailItem
              value="mc"
              label="Trials"
              icon={<ChartScatter className="size-4" />}
            />
            <NavRailItem value="sweep" label="Sweep" icon={<Activity className="size-4" />} />
          </NavRail>
        )}
        main={mainSurface}
        right={workspaceTab === "studio" && !DEMO ? <Inspector /> : undefined}
        bottom={<StatusBar start={DEMO ? DEMO_STATUS : statusStart} end={statusEnd} />}
      />
      {/* A file name or a command has no spaces. */}
      <Toaster className="wrap-anywhere" />
    </TooltipProvider>
  );
}

export default App;
