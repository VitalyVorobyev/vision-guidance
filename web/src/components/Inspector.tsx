import { useState } from "react";
import { Tabs } from "@vitavision/ui";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { CellNotice } from "./CellMenu";
import { ErrorCallout } from "./ErrorCallout";
import { MapMakerTab } from "./MapMakerTab";
import { SetupTab } from "./SettingsTabs";
import { TaskTab } from "./TaskTab";

type InspectorTab = "live" | "setup" | "mapmaker";

export function Inspector() {
  const [tab, setTab] = useState<InspectorTab>("live");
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
            { id: "live", label: "Live" },
            { id: "setup", label: "Setup" },
            { id: "mapmaker", label: "MapMaker" },
          ]}
        />
      </div>
      <div
        role="tabpanel"
        id={`inspector-panel-${tab}`}
        aria-labelledby={`inspector-tab-${tab}`}
        className="min-h-0 flex-1 overflow-y-auto p-2.5"
      >
        {error && <ErrorCallout title="The run failed" messages={error.messages} className="mb-3" />}
        <CellNotice className="mb-3" />
        {tab === "live" ? <TaskTab /> : tab === "setup" ? <SetupTab /> : <MapMakerTab />}
      </div>
    </div>
  );
}
