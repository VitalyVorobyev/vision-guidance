import { useEffect } from "react";
import { Toaster, TooltipProvider, initTheme } from "@vitavision/ui";
import { AppShell, NavRail, NavRailItem, StatusBar } from "@vitavision/workbench";
import { Activity, Eye, GitCompare } from "lucide-react";
import { CameraStage2D } from "./components/CameraStage2D";
import { ComparePanel } from "./components/ComparePanel";
import { ControlRail } from "./components/ControlRail";
import { PlaybackBar } from "./components/PlaybackBar";
import { SweepPanel } from "./components/SweepPanel";
import { TelemetryPanel } from "./components/TelemetryPanel";
import { Toolbar } from "./components/Toolbar";
import { Viewport3D } from "./components/Viewport3D";
import { useGuidanceStore, type WorkspaceTab } from "./store/useGuidanceStore";

export function App() {
  const init = useGuidanceStore((s) => s.init);
  const workspaceTab = useGuidanceStore((s) => s.workspaceTab);
  const setWorkspaceTab = useGuidanceStore((s) => s.setWorkspaceTab);
  const runData = useGuidanceStore((s) => s.runData);
  const stepIndex = useGuidanceStore((s) => s.stepIndex);

  useEffect(() => {
    initTheme();
    void init();
  }, [init]);

  const summary = runData?.log.summary;
  const current = runData?.log.steps[stepIndex];

  const mainSurface =
    workspaceTab === "studio" ? (
      <div className="flex h-full flex-col overflow-hidden bg-ground">
        <div className="grid min-h-0 flex-1 grid-cols-1 gap-px bg-line xl:grid-cols-2">
          <div className="min-h-0 overflow-hidden">
            <Viewport3D />
          </div>
          <div className="min-h-0 overflow-hidden">
            <CameraStage2D />
          </div>
        </div>
        <PlaybackBar />
      </div>
    ) : workspaceTab === "compare" ? (
      <ComparePanel />
    ) : (
      <SweepPanel />
    );

  const statusStart = [
    { label: "Scenario", value: runData?.log.scenario_id },
    { label: "Fidelity", value: runData?.log.fidelity },
    { label: "Seed", value: runData ? String(runData.log.seed) : undefined },
  ];

  const statusEnd = [
    {
      label: "CT RMS",
      value: summary ? `${summary.cross_track_rms_mm.toFixed(3)} mm` : undefined,
    },
    {
      label: "Yaw RMS",
      value: summary ? `${summary.yaw_rms_deg.toFixed(2)}°` : undefined,
    },
    {
      label: "Coverage",
      value: summary ? `${summary.tracking_coverage_pct.toFixed(1)}%` : undefined,
    },
    {
      label: "t_sim",
      value: current ? `${current.sim_time_s.toFixed(2)} s` : undefined,
    },
  ];

  return (
    <TooltipProvider>
      <AppShell
        storageKey="vision-guidance-shell"
        leftSize={{ defaultSize: 300, minSize: 260, maxSize: 420, collapsible: true }}
        rightSize={{ defaultSize: 410, minSize: 320, maxSize: 640, collapsible: true }}
        header={<Toolbar />}
        rail={
          <NavRail
            value={workspaceTab}
            onValueChange={(v) => setWorkspaceTab(v as WorkspaceTab)}
          >
            <NavRailItem value="studio" label="Studio" icon={<Eye className="size-4" />} />
            <NavRailItem
              value="compare"
              label="Compare"
              icon={<GitCompare className="size-4" />}
            />
            <NavRailItem value="sweep" label="Sweep" icon={<Activity className="size-4" />} />
          </NavRail>
        }
        left={<ControlRail />}
        main={mainSurface}
        right={<TelemetryPanel />}
        bottom={<StatusBar start={statusStart} end={statusEnd} />}
      />
      <Toaster />
    </TooltipProvider>
  );
}

export default App;
