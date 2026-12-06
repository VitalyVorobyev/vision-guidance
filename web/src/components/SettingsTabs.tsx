import { Badge, Button, Field, NumberInput, Section, Slider, Switch } from "@vitavision/ui";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { FIDELITY_NAME, FIDELITY_TAG, experimentOf, shortTitle } from "../lib/scenarioBrowser";
import { useViewStore } from "../store/useViewStore";
import { lawColour } from "../lib/poseReach";
import type { ControllerMode, ShapePreset } from "../types/api";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";

const SHAPE_CHOICES: ChoiceOption<ShapePreset>[] = [
  { value: "kidney", label: "Kidney" },
  { value: "bracket_l", label: "Bracket L" },
  { value: "plate_with_hole", label: "Plate+Hole" },
  { value: "plate", label: "Plate" },
  { value: "straight_edge", label: "Bar" },
];

const CONTROLLER_CHOICES: ChoiceOption<ControllerMode>[] = [
  { value: "contour_closed_loop", label: "Contour feedback" },
  { value: "open_loop_baseline", label: "Open loop" },
  { value: "pbvs", label: "PBVS" },
  { value: "ibvs", label: "IBVS" },
];

function ApplyNote() {
  return (
    <p className="text-[11px] leading-snug text-fg-muted">
      Changes take effect when you press <span className="font-medium text-fg">Run simulation</span>{" "}
      in the header.
    </p>
  );
}

/** The scenario on screen, in words, and the way to choose another. */
function ScenarioSummary() {
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const setBrowserOpen = useViewStore((s) => s.setBrowserOpen);
  const sc = scenarios.find((d) => d.slug === activeScenario);
  if (!sc) return <p className="text-[11px] text-fg-muted">Loading scenarios…</p>;
  return (
    <div className="flex flex-col gap-1.5">
      <div className="flex items-baseline gap-2">
        <span className="font-mono text-[11px] text-fg-muted">{experimentOf(sc)}</span>
        <span className="min-w-0 flex-1 text-xs leading-snug font-semibold text-fg">{shortTitle(sc)}</span>
        <span className="font-mono text-[10px] text-fg-muted" title={FIDELITY_NAME[sc.fidelity]}>
          {FIDELITY_TAG[sc.fidelity] ?? sc.fidelity}
        </span>
      </div>
      {sc.tags && sc.tags.length > 0 && (
        <span className="flex flex-wrap gap-1">
          {sc.tags.map((t) => (
            <span key={t} className="rounded bg-fg/6 px-1 py-px text-[10px] text-fg-muted">
              {t}
            </span>
          ))}
        </span>
      )}
      <p className="line-clamp-3 text-[11px] leading-snug text-fg-muted">{sc.goal || sc.description}</p>
      <Button variant="secondary" size="sm" onClick={() => setBrowserOpen(true)} className="self-start">
        Change scenario…
      </Button>
    </div>
  );
}

/** The selected scenario's guidance laws, or none for contour/other scenarios. */
function useLaws() {
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const meta = scenarios.find((d) => d.slug === activeScenario);
  return { meta, laws: meta?.guidance_laws ?? [], isPoseReach: (meta?.guidance_laws?.length ?? 0) > 0 };
}

export function ScenarioTab() {
  const { isPoseReach } = useLaws();
  const runSeed = useGuidanceStore((s) => s.runData?.log.seed);
  const seedTouched = useGuidanceStore((s) => s.seedTouched);
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const seed = useGuidanceStore((s) => s.seed);
  const shapePreset = useGuidanceStore((s) => s.shapePreset);
  const setParams = useGuidanceStore((s) => s.setParams);
  const meta = scenarios.find((d) => d.slug === activeScenario);
  const isImageRun = /^(e1|e2|e3|e4|e5)_/.test(activeScenario) || meta?.fidelity === "synthetic_image";

  return (
    <div className="flex flex-col gap-3">
      <Section title="Scenario">
        <ScenarioSummary />
      </Section>

      <Section title={isPoseReach ? "Seed" : "Workpiece & seed"}>
        {!isPoseReach && (
        <Field label="Target geometry">
          <ChoiceGroup
            ariaLabel="Workpiece shape"
            value={shapePreset}
            options={SHAPE_CHOICES.map((opt) => ({ ...opt, disabled: !isImageRun }))}
            onValueChange={(v) => setParams({ shapePreset: v })}
            columns={3}
          />
        </Field>
        )}
        <Field
          label="Deterministic seed"
          {...(isPoseReach
            ? { description: "The seed draws the part pose and the imperfect start pose." }
            : {})}
        >
          <NumberInput
            value={isPoseReach && !seedTouched && runSeed != null ? runSeed : seed}
            step={1}
            min={0}
            max={999999}
            onValueChange={(v) => setParams({ seed: Math.max(0, Math.round(v)) })}
          />
        </Field>
        <ApplyNote />
      </Section>
    </div>
  );
}

export function PerturbTab() {
  const disturbanceMm = useGuidanceStore((s) => s.disturbanceMm);
  const disturbanceYawDeg = useGuidanceStore((s) => s.disturbanceYawDeg);
  const delayMs = useGuidanceStore((s) => s.delayMs);
  const dropoutEnabled = useGuidanceStore((s) => s.dropoutEnabled);
  const calibMismatchMm = useGuidanceStore((s) => s.calibMismatchMm);
  const calibMismatchDeg = useGuidanceStore((s) => s.calibMismatchDeg);
  const setParams = useGuidanceStore((s) => s.setParams);

  const { isPoseReach } = useLaws();
  const calibMismatchZMm = useGuidanceStore((s) => s.calibMismatchZMm);
  if (isPoseReach) {
    return (
      <div className="flex flex-col gap-3">
        <ApplyNote />
        <p className="text-[11px] leading-snug text-fg-muted">
          This scenario fixes its own noise, delay and hand-eye mismatch; they are listed on the
          Task tab under “How this is simulated”. Pick a different scenario to change them.
        </p>
        <Section title="Extra hand-eye error">
          <Field label="True camera Z offset (mm)">
            <Slider
              value={calibMismatchZMm}
              min={-6}
              max={6}
              step={0.5}
              readout={`${calibMismatchZMm.toFixed(1)} mm`}
              onValueChange={(v) => setParams({ calibMismatchZMm: v })}
            />
          </Field>
        </Section>
      </div>
    );
  }

  return (
    <div className="flex flex-col gap-3">
      <ApplyNote />
      <Section title="Workpiece step disturbance">
        <Field label="Lateral shift ΔY (mm)">
          <Slider
            value={disturbanceMm}
            min={-10}
            max={10}
            step={0.5}
            readout={`${disturbanceMm.toFixed(1)} mm`}
            onValueChange={(v) => setParams({ disturbanceMm: v })}
          />
        </Field>
        <Field label="Yaw shift Δψ (deg)">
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

      <Section title="Timing & observation dropouts">
        <Field label="Transport delay (ms)">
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

      <Section title="Unmodeled hand-eye mismatch">
        <Field label="True camera Y offset (mm)">
          <Slider
            value={calibMismatchMm}
            min={-5}
            max={5}
            step={0.5}
            readout={`${calibMismatchMm.toFixed(1)} mm`}
            onValueChange={(v) => setParams({ calibMismatchMm: v })}
          />
        </Field>
        <Field label="True camera yaw error (deg)">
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
  );
}

function GuidanceLawPicker() {
  const { laws } = useLaws();
  const guidanceLaw = useGuidanceStore((s) => s.guidanceLaw);
  const useEstimator = useGuidanceStore((s) => s.useEstimator);
  const setParams = useGuidanceStore((s) => s.setParams);
  const current = laws.find((l) => l.id === guidanceLaw);
  const canFilter = current?.supports_estimator ?? false;

  return (
    <div className="flex flex-col gap-3">
      <ApplyNote />
      <Section title="Guidance law" hint="How the robot turns what the camera sees into motion.">
        <div role="radiogroup" aria-label="Guidance law" className="flex flex-col gap-1.5">
          {laws.map((l, i) => {
            const active = l.id === guidanceLaw;
            return (
              <button
                key={l.id}
                type="button"
                role="radio"
                aria-checked={active}
                onClick={() => setParams({ guidanceLaw: l.id })}
                className={`rounded-control border px-2 py-1.5 text-left transition-colors focus-visible:outline-2 focus-visible:outline-signal ${
                  active ? "border-signal bg-signal/10" : "border-line bg-ground/50 hover:border-fg-muted/50"
                }`}
              >
                <span className="flex items-center gap-1.5 text-xs font-semibold text-fg">
                  <span
                    className="inline-block size-2.5 shrink-0 rounded-full"
                    style={{ backgroundColor: lawColour(l.id, i) }}
                  />
                  {l.label}
                </span>
                <span className="mt-0.5 block text-[11px] leading-snug text-fg-muted">
                  {l.description}
                </span>
              </button>
            );
          })}
        </div>
      </Section>
      <Section title="Target pose filter">
        <Switch
          checked={useEstimator && canFilter}
          disabled={!canFilter}
          onCheckedChange={(v) => setParams({ useEstimator: v })}
          label="Filter the measured part pose"
        />
        <p className="mt-1 text-[11px] leading-snug text-fg-muted">
          {canFilter
            ? "Smooths the part pose and predicts it forward to the present, which compensates measurement delay."
            : "Not available for this law: it uses a single measurement and ignores later images."}
        </p>
      </Section>
    </div>
  );
}

export function ControlTab() {
  const controllerOverride = useGuidanceStore((s) => s.controllerOverride);
  const setParams = useGuidanceStore((s) => s.setParams);
  const { isPoseReach } = useLaws();
  if (isPoseReach) return <GuidanceLawPicker />;

  return (
    <div className="flex flex-col gap-3">
      <ApplyNote />
      <Section title="Controller formulation">
        <Field label="Active policy">
          <ChoiceGroup
            ariaLabel="Controller mode"
            value={controllerOverride}
            options={CONTROLLER_CHOICES}
            onValueChange={(v) => setParams({ controllerOverride: v })}
            columns={2}
          />
        </Field>
      </Section>

      <Section title="Safety & frame guarantees">
        <div className="flex flex-col gap-1.5 text-[11px] text-fg-muted">
          <div className="flex items-center justify-between">
            <span>Truth isolation</span>
            <Badge tone="normal">Assumed calibration only</Badge>
          </div>
          <div className="flex items-center justify-between">
            <span>Pose association</span>
            <Badge tone="info">Exposure time</Badge>
          </div>
          <div className="flex items-center justify-between">
            <span>Loss policy</span>
            <Badge tone="warning">Hold → Stopped</Badge>
          </div>
        </div>
      </Section>
    </div>
  );
}
