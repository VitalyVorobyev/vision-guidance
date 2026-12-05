import { useState } from "react";
import { Callout, Tabs } from "@vitavision/ui";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { ControlTab, PerturbTab, ScenarioTab } from "./SettingsTabs";
import { TaskTab } from "./TaskTab";

type InspectorTab = "task" | "scenario" | "perturb" | "control";

export function Inspector() {
  const [tab, setTab] = useState<InspectorTab>("task");
  const error = useGuidanceStore((s) => s.error);

  return (
    <div className="flex h-full flex-col overflow-hidden bg-surface">
      <div className="shrink-0 border-b border-line px-2.5 py-1.5">
        <Tabs
          label="Inspector"
          idPrefix="inspector"
          active={tab}
          onSelect={setTab}
          items={[
            { id: "task", label: "Task" },
            { id: "scenario", label: "Scenario" },
            { id: "perturb", label: "Perturb" },
            { id: "control", label: "Control" },
          ]}
        />
      </div>
      <div
        role="tabpanel"
        id={`inspector-panel-${tab}`}
        aria-labelledby={`inspector-tab-${tab}`}
        className="min-h-0 flex-1 overflow-y-auto p-2.5"
      >
        {error && (
          <Callout tone="error" title="Simulation error" className="mb-3">
            {error}
          </Callout>
        )}
        {tab === "task" && <TaskTab />}
        {tab === "scenario" && <ScenarioTab />}
        {tab === "perturb" && <PerturbTab />}
        {tab === "control" && <ControlTab />}
      </div>
    </div>
  );
}
