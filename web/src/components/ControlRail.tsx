import { useState } from "react";
import {
  Badge,
  Button,
  Callout,
  Field,
  NumberInput,
  Section,
  Slider,
  Switch,
  Tabs,
} from "@vitavision/ui";
import { Play } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import type { ControllerMode, ShapePreset } from "../types/api";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";

type RailTab = "scenario" | "perturb" | "control";

const SCENARIO_CHOICES: ChoiceOption<string>[] = [
  { value: "e4_eye_in_hand_contour_follow", label: "E4 Eye-in-Hand", note: "Img" },
  { value: "e4_open_loop_baseline", label: "E4 Open-Loop", note: "Img" },
  { value: "e4_occlusion_hold_stop", label: "E4 Occlusion", note: "Img" },
  { value: "e1_external_line_open_loop", label: "E1 External LSD", note: "Img" },
  { value: "e0_line_follow_disturbance", label: "E0 Line + Step", note: "Ana" },
  { value: "e0_pbvs_converge", label: "E0 PBVS", note: "Ana" },
  { value: "e0_ibvs_converge", label: "E0 IBVS", note: "Ana" },
  { value: "e0_calibration_mismatch", label: "E0 Calib Bias", note: "Ana" },
  { value: "e0_lost_observation_stop", label: "E0 Loss Stop", note: "Ana" },
];

const SHAPE_CHOICES: ChoiceOption<ShapePreset>[] = [
  { value: "kidney", label: "Kidney" },
  { value: "bracket_l", label: "Bracket L" },
  { value: "plate_with_hole", label: "Plate+Hole" },
  { value: "plate", label: "Plate" },
  { value: "straight_edge", label: "Bar" },
];

const CONTROLLER_CHOICES: ChoiceOption<ControllerMode>[] = [
  { value: "contour_closed_loop", label: "Contour FB" },
  { value: "open_loop_baseline", label: "Open-Loop" },
  { value: "pbvs", label: "PBVS" },
  { value: "ibvs", label: "IBVS" },
];

export function ControlRail() {
  const [tab, setTab] = useState<RailTab>("scenario");

  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const selectScenario = useGuidanceStore((s) => s.selectScenario);
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const seed = useGuidanceStore((s) => s.seed);
  const shapePreset = useGuidanceStore((s) => s.shapePreset);
  const controllerOverride = useGuidanceStore((s) => s.controllerOverride);
  const disturbanceMm = useGuidanceStore((s) => s.disturbanceMm);
  const disturbanceYawDeg = useGuidanceStore((s) => s.disturbanceYawDeg);
  const delayMs = useGuidanceStore((s) => s.delayMs);
  const dropoutEnabled = useGuidanceStore((s) => s.dropoutEnabled);
  const calibMismatchMm = useGuidanceStore((s) => s.calibMismatchMm);
  const calibMismatchDeg = useGuidanceStore((s) => s.calibMismatchDeg);
  const setParams = useGuidanceStore((s) => s.setParams);
  const runSimulation = useGuidanceStore((s) => s.runSimulation);
  const running = useGuidanceStore((s) => s.running);
  const error = useGuidanceStore((s) => s.error);

  const activeMeta = scenarios.find((d) => d.slug === activeScenario);
  const isImageRun = activeScenario.startsWith("e1_") || activeScenario.startsWith("e2_") || activeScenario.startsWith("e4_");

  return (
    <div className="flex h-full flex-col overflow-hidden bg-surface">
      <div className="shrink-0 border-b border-line px-2.5 py-1.5">
        <Tabs
          label="Experiment parameters"
          active={tab}
          onSelect={(v) => setTab(v as RailTab)}
          items={[
            { id: "scenario", label: "Scenario" },
            { id: "perturb", label: "Perturb" },
            { id: "control", label: "Control" },
          ]}
        />
      </div>

      <div className="min-h-0 flex-1 overflow-y-auto p-2.5">
        {tab === "scenario" && (
          <div className="flex flex-col gap-3">
            <Section title="Experiment Benchmark">
              <ChoiceGroup
                ariaLabel="Benchmark scenario"
                value={activeScenario}
                options={SCENARIO_CHOICES}
                onValueChange={selectScenario}
                columns={2}
              />
              {activeMeta && (
                <p className="mt-1.5 text-[11px] leading-snug text-fg-muted">
                  {activeMeta.description}
                </p>
              )}
            </Section>

            <Section title="Workpiece & Seed">
              <Field label="Target Geometry">
                <ChoiceGroup
                  ariaLabel="Workpiece shape"
                  value={shapePreset}
                  options={SHAPE_CHOICES.map((opt) => ({
                    ...opt,
                    disabled: !isImageRun,
                  }))}
                  onValueChange={(v) => setParams({ shapePreset: v })}
                  columns={3}
                />
              </Field>
              <Field label="Deterministic Seed">
                <NumberInput
                  value={seed}
                  step={1}
                  min={0}
                  max={999999}
                  onValueChange={(v) => setParams({ seed: Math.max(0, Math.round(v)) })}
                />
              </Field>
            </Section>
          </div>
        )}

        {tab === "perturb" && (
          <div className="flex flex-col gap-3">
            <Section title="Workpiece Step Disturbance">
              <Field label="Lateral Shift ΔY (mm)">
                <Slider
                  value={disturbanceMm}
                  min={-10}
                  max={10}
                  step={0.5}
                  readout={`${disturbanceMm.toFixed(1)} mm`}
                  onValueChange={(v) => setParams({ disturbanceMm: v })}
                />
              </Field>
              <Field label="Yaw Shift Δψ (deg)">
                <Slider
                  value={disturbanceYawDeg}
                  min={-6}
                  max={6}
                  step={0.5}
                  readout={`${disturbanceYawDeg.toFixed(1)}°`}
                  onValueChange={(v) => setParams({ disturbanceYawDeg: v })}
                />
              </Field>
            </Section>

            <Section title="Timing & Observation Dropouts">
              <Field label="Transport Delay (ms)">
                <Slider
                  value={delayMs}
                  min={0}
                  max={150}
                  step={5}
                  readout={`${delayMs.toFixed(0)} ms`}
                  onValueChange={(v) => setParams({ delayMs: v })}
                />
              </Field>
              <Switch
                checked={dropoutEnabled}
                onCheckedChange={(v) => setParams({ dropoutEnabled: v })}
                label="Inject occlusion / dropout window"
              />
            </Section>

            <Section title="Unmodeled Hand-Eye Mismatch">
              <Field label="True Camera Y Offset (mm)">
                <Slider
                  value={calibMismatchMm}
                  min={-5}
                  max={5}
                  step={0.5}
                  readout={`${calibMismatchMm.toFixed(1)} mm`}
                  onValueChange={(v) => setParams({ calibMismatchMm: v })}
                />
              </Field>
              <Field label="True Camera Yaw Error (deg)">
                <Slider
                  value={calibMismatchDeg}
                  min={-3}
                  max={3}
                  step={0.25}
                  readout={`${calibMismatchDeg.toFixed(2)}°`}
                  onValueChange={(v) => setParams({ calibMismatchDeg: v })}
                />
              </Field>
            </Section>
          </div>
        )}

        {tab === "control" && (
          <div className="flex flex-col gap-3">
            <Section title="Controller Formulation">
              <Field label="Active Policy">
                <ChoiceGroup
                  ariaLabel="Controller mode"
                  value={controllerOverride}
                  options={CONTROLLER_CHOICES}
                  onValueChange={(v) => setParams({ controllerOverride: v })}
                  columns={2}
                />
              </Field>
            </Section>

            <Section title="Safety & Frame Guarantees">
              <div className="flex flex-col gap-1.5 text-[11px] text-fg-muted">
                <div className="flex items-center justify-between">
                  <span>Truth Isolation</span>
                  <Badge tone="normal">AssumedCal Only</Badge>
                </div>
                <div className="flex items-center justify-between">
                  <span>Pose Association</span>
                  <Badge tone="info">Exposure Time</Badge>
                </div>
                <div className="flex items-center justify-between">
                  <span>Loss Policy</span>
                  <Badge tone="warning">Hold → Stopped</Badge>
                </div>
              </div>
            </Section>
          </div>
        )}

        {error && (
          <Callout tone="error" title="Simulation error" className="mt-3">
            {error}
          </Callout>
        )}
      </div>

      <div className="shrink-0 border-t border-line p-2.5">
        <Button className="w-full" onClick={() => void runSimulation()} disabled={running}>
          <Play className="size-3.5" />
          {running ? "Stepping UR5e…" : "Run Deterministic Simulation"}
        </Button>
      </div>
    </div>
  );
}
