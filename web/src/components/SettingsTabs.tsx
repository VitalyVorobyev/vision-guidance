import { Badge, Button, Field, NumberInput, Section, Slider, Switch, Tooltip } from "@vitavision/ui";
import { Info, Shuffle, SlidersHorizontal } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { useEditorStore } from "../store/useEditorStore";
import { FIDELITY_NAME, FIDELITY_TAG, experimentOf, shortTitle } from "../lib/scenarioBrowser";
import { useViewStore } from "../store/useViewStore";
import { lawColour } from "../lib/poseReach";
import { familyFlags, scenarioFamily, staticCameraScenario } from "../lib/runFamily";
import { type Changes, SETTINGS, type SettingKey, settingsOf } from "../lib/settings";
import type { ControllerMode, ScenarioSettings, ShapePreset, StereoRigMode } from "../types/api";
import { onRadioKeyDown, radioTabStop } from "../lib/radioKeys";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";
import { ShapeThumbnail, shapeFor } from "./WorkpieceGlyph";

const SHAPE_CHOICES: { value: ShapePreset; label: string }[] = [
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

const STEREO_CHOICES: ChoiceOption<StereoRigMode>[] = [
  { value: "mono", label: "Mono" },
  { value: "wrist_stereo", label: "Wrist L|R" },
  { value: "ceiling_stereo", label: "Ceiling L|R" },
  { value: "dual_stereo", label: "Dual" },
];

function useScenarioContext() {
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const meta = scenarios.find((d) => d.slug === activeScenario);
  const laws = meta?.guidance_laws ?? [];
  const { poseReach: isPoseReach, laser: isLaser, objectFollow: isObjectFollow } = familyFlags(
    scenarioFamily(activeScenario, meta),
  );
  const isImageRun =
    /^(e1|e2|e3|e4|e5)_/.test(activeScenario) || meta?.fidelity === "synthetic_image";
  const isStaticCamera = isObjectFollow && staticCameraScenario(activeScenario, meta);
  return { meta, laws, isPoseReach, isLaser, isImageRun, isObjectFollow, isStaticCamera };
}

/** The scenario's own values. */
function useOwn(): ScenarioSettings | undefined {
  return useGuidanceStore((s) => settingsOf(s.scenarios, s.activeScenario));
}

/** The value of a setting for the next run: what the user chose, else that of the scenario. */
function useSetting<K extends SettingKey>(key: K): NonNullable<Changes[K]> | null {
  const own = useOwn();
  const changed = useGuidanceStore((s) => s.changes[key]);
  return (changed ?? own?.[key] ?? null) as NonNullable<Changes[K]> | null;
}

/** Moves the focus into `box`, before the button that has it goes away. */
function focusInto(box: Element | null | undefined) {
  const control = '[role=slider], [role=switch], [role=radio][tabindex="0"], input, select, button';
  (box?.matches(control) ? (box as HTMLElement) : box?.querySelector<HTMLElement>(control))?.focus();
}

/** Below a changed setting: the value of the scenario, and the way back to it. */
function ChangedMark({ name }: { name: SettingKey }) {
  const own = useOwn()?.[name];
  const changed = useGuidanceStore((s) => s.changes[name] !== undefined && s.activeCustomConfig == null);
  const resetSettings = useGuidanceStore((s) => s.resetSettings);
  if (!changed) return null;
  const { label, text } = SETTINGS[name];
  return (
    <div className="mt-1 flex items-center justify-between gap-2 border-l-2 border-amber-500 pl-2 text-[11px] text-fg">
      <span>Changed.{own != null && ` Scenario: ${text(own)}`}</span>
      <Button
        size="sm"
        variant="ghost"
        onClick={(e) => {
          focusInto(e.currentTarget.parentElement?.previousElementSibling);
          resetSettings(name);
        }}
        aria-label={`Undo the change of ${label}`}
      >
        Undo
      </Button>
    </div>
  );
}

/** How many settings differ from the scenario, and the way back for all of them. */
function ChangedSettings() {
  const n = useGuidanceStore((s) => (s.activeCustomConfig == null ? Object.keys(s.changes).length : 0));
  const resetSettings = useGuidanceStore((s) => s.resetSettings);
  if (n === 0) return null;
  return (
    <div
      role="status"
      className="flex items-center justify-between gap-2 rounded-control border border-amber-500 bg-ground/50 px-2.5 py-1.5 text-[11px] text-fg"
    >
      <span>{n === 1 ? "1 setting differs" : `${n} settings differ`} from the scenario.</span>
      <Button
        size="sm"
        variant="secondary"
        onClick={(e) => {
          focusInto(e.currentTarget.parentElement?.nextElementSibling);
          resetSettings();
        }}
      >
        Undo all
      </Button>
    </div>
  );
}

type NumberKey =
  | "disturbance_mm"
  | "disturbance_yaw_deg"
  | "delay_ms"
  | "calib_mismatch_mm"
  | "calib_mismatch_deg"
  | "calib_mismatch_z_mm"
  | "part_elevation_mm";

interface Range {
  label: string;
  min: number;
  max: number;
  step: number;
  readout: (v: number) => string;
}

function RangeSlider({
  range,
  value,
  own,
  onChange,
}: {
  range: Range;
  value: number | null;
  /** The scenario's value. It can lie outside the usual range, and the way back to it stays open. */
  own: number | null | undefined;
  onChange: (v: number) => void;
}) {
  const ignored = useGuidanceStore((s) => s.activeCustomConfig != null);
  const { label, min, max, step, readout } = range;
  return (
    <Field label={label}>
      <Slider
        aria-label={label}
        disabled={ignored}
        value={value ?? 0}
        min={Math.min(min, own ?? min, value ?? min)}
        max={Math.max(max, own ?? max, value ?? max)}
        step={step}
        readout={value == null ? "of the scenario" : readout(value)}
        onValueChange={onChange}
      />
    </Field>
  );
}

function SliderSetting({ name, ...range }: Range & { name: NumberKey }) {
  const own = useOwn()?.[name];
  const value = useSetting(name);
  const changeSettings = useGuidanceStore((s) => s.changeSettings);
  return (
    <div>
      <RangeSlider range={range} value={value} own={own} onChange={(v) => changeSettings({ [name]: v })} />
      <ChangedMark name={name} />
    </div>
  );
}

function PartPoseSettings() {
  const own = useOwn()?.part_tilt_deg;
  const tilt = useSetting("part_tilt_deg");
  const changeSettings = useGuidanceStore((s) => s.changeSettings);
  const range = { min: -15, max: 15, step: 1, readout: (v: number) => `${v.toFixed(0)}°` };
  const [roll, pitch] = tilt ?? [0, 0];
  return (
    <>
      <SliderSetting
        name="part_elevation_mm"
        label="Part elevation (mm)"
        min={-20}
        max={120}
        step={5}
        readout={(v) => `${v.toFixed(0)} mm`}
      />
      <RangeSlider
        range={{ label: "Part roll (°)", ...range }}
        value={tilt && roll}
        own={own?.[0]}
        onChange={(v) => changeSettings({ part_tilt_deg: [v, pitch] })}
      />
      <div>
        <RangeSlider
          range={{ label: "Part pitch (°)", ...range }}
          value={tilt && pitch}
          own={own?.[1]}
          onChange={(v) => changeSettings({ part_tilt_deg: [roll, v] })}
        />
        <ChangedMark name="part_tilt_deg" />
      </div>
    </>
  );
}

function ScenarioHeaderRow() {
  const { meta } = useScenarioContext();
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const runData = useGuidanceStore((s) => s.runData);
  const setWorkspaceTab = useGuidanceStore((s) => s.setWorkspaceTab);
  const openText = useEditorStore((s) => s.openText);
  const loadPreset = useEditorStore((s) => s.loadPreset);
  const setBrowserOpen = useViewStore((s) => s.setBrowserOpen);
  // A Vision Lab run belongs to no scenario of the catalogue; its configuration opens all the same.
  if (!meta && !runData) return <p className="text-[11px] text-fg-muted">Loading scenarios…</p>;

  const handleOpenInEditor = () => {
    const raw = runData?.log.config;
    if (raw && typeof (raw as { id?: unknown }).id === "string") {
      void openText(JSON.stringify(raw, null, 2));
    } else {
      void loadPreset(activeScenario);
    }
    setWorkspaceTab("editor");
  };

  return (
    <div className="flex items-center justify-between gap-1.5 rounded-control border border-line bg-ground/50 px-2 py-1.5">
      <div className="min-w-0 flex-1">
        <div className="flex items-center gap-1.5">
          {meta ? (
            <>
              <span className="font-mono text-[10px] text-fg-muted">{experimentOf(meta)}</span>
              <span className="truncate text-xs font-semibold text-fg">{shortTitle(meta)}</span>
              <span
                className="shrink-0 font-mono text-[10px] text-fg-muted"
                title={FIDELITY_NAME[meta.fidelity]}
              >
                {FIDELITY_TAG[meta.fidelity] ?? meta.fidelity}
              </span>
            </>
          ) : (
            <span className="truncate font-mono text-xs text-fg" title={activeScenario}>
              {activeScenario}
            </span>
          )}
        </div>
      </div>
      <Tooltip content="Open full parameters, 3D surface geometry, and JSON in Scenario Editor">
        <Button variant="ghost" size="sm" onClick={handleOpenInEditor} aria-label="Edit in Scenario Editor">
          <SlidersHorizontal className="size-3.5" />
        </Button>
      </Tooltip>
      <Button variant="secondary" size="sm" onClick={() => setBrowserOpen(true)}>
        Change…
      </Button>
    </div>
  );
}

function WorkpieceGrid({
  value,
  onChange,
}: {
  value: ShapePreset | null;
  onChange: (v: ShapePreset) => void;
}) {
  const tabStop = radioTabStop(SHAPE_CHOICES, value ?? "");
  return (
    <div role="radiogroup" aria-label="Workpiece shape" onKeyDown={onRadioKeyDown} className="grid grid-cols-3 gap-1.5">
      {SHAPE_CHOICES.map((opt) => {
        const active = opt.value === value;
        return (
          <button
            key={opt.value}
            type="button"
            role="radio"
            aria-checked={active}
            tabIndex={opt.value === tabStop ? 0 : -1}
            onClick={() => onChange(opt.value)}
            className={`flex flex-col items-center gap-1 rounded-control border px-1.5 py-1.5 text-[11px] transition-colors focus-visible:outline-2 focus-visible:outline-signal disabled:cursor-not-allowed disabled:opacity-45 ${
              active
                ? "border-signal bg-signal/12 font-medium text-fg"
                : "border-line bg-ground/50 text-fg-muted hover:border-fg-muted/50 hover:text-fg"
            }`}
          >
            <ShapeThumbnail shape={opt.value} className="h-6 w-9" />
            <span className="truncate">{opt.label}</span>
          </button>
        );
      })}
    </div>
  );
}

function GuidanceLawCompact() {
  const { laws } = useScenarioContext();
  const guidanceLaw = useSetting("guidance_law");
  const useEstimator = useSetting("use_estimator") ?? false;
  const fovGovernor = useSetting("fov_governor") ?? false;
  const changeSettings = useGuidanceStore((s) => s.changeSettings);
  const current = laws.find((l) => l.id === guidanceLaw);
  const canFilter = current?.supports_estimator ?? false;

  return (
    <div className="flex flex-col gap-2.5">
      <div role="radiogroup" aria-label="Guidance law" onKeyDown={onRadioKeyDown} className="grid grid-cols-2 gap-1.5">
        {laws.map((l, i) => {
          const active = l.id === guidanceLaw;
          return (
            <button
              key={l.id}
              type="button"
              role="radio"
              aria-checked={active}
              tabIndex={l.id === (current ?? laws[0])?.id ? 0 : -1}
              onClick={() => changeSettings({ guidance_law: l.id })}
              className={`flex items-center justify-between gap-1 rounded-control border px-2 py-1.5 text-left text-xs transition-colors focus-visible:outline-2 focus-visible:outline-signal ${
                active
                  ? "border-signal bg-signal/12 font-semibold text-fg"
                  : "border-line bg-ground/50 text-fg-muted hover:border-fg-muted/50 hover:text-fg"
              }`}
            >
              <span className="flex min-w-0 items-center gap-1.5">
                <span
                  className="inline-block size-2 shrink-0 rounded-full"
                  style={{ backgroundColor: lawColour(l.id, i) }}
                />
                <span className="truncate">{l.label}</span>
              </span>
              <Tooltip content={l.description}>
                <span
                  className="shrink-0 text-fg-muted hover:text-fg"
                  aria-label={`About ${l.label}`}
                >
                  <Info className="size-3" />
                </span>
              </Tooltip>
            </button>
          );
        })}
      </div>
      <ChangedMark name="guidance_law" />
      <div className="flex items-center justify-between gap-2">
        <Switch
          checked={useEstimator && canFilter}
          disabled={!canFilter}
          onCheckedChange={(v) => changeSettings({ use_estimator: v })}
          label="Target pose filter"
        />
        <Tooltip
          content={
            canFilter
              ? "Filters the measured part pose and predicts forward to compensate delay."
              : "Unavailable for Look-then-move (uses only the first frame)."
          }
        >
          <button type="button" className="text-fg-muted hover:text-fg" aria-label="About target pose filter">
            <Info className="size-3.5" />
          </button>
        </Tooltip>
      </div>
      <ChangedMark name="use_estimator" />
      <ToggleRow
        checked={fovGovernor}
        onChange={(v) => changeSettings({ fov_governor: v })}
        label="FOV governor"
        about="Scales the commanded twist so the model points stay inside the image margin (LIT-010)."
      />
      <ChangedMark name="fov_governor" />
    </div>
  );
}

/** G7: the follower's two switches. Everything else about the run comes from the scenario. */
function ObjectFollowControls() {
  const feedforward = useSetting("feedforward") ?? false;
  const fovGovernor = useSetting("fov_governor") ?? false;
  const changeSettings = useGuidanceStore((s) => s.changeSettings);
  return (
    <div className="flex flex-col gap-2.5">
      <div className="flex items-center justify-between text-[11px]">
        <span className="text-fg-muted">Active policy</span>
        <Badge tone="info">6-DoF object follower</Badge>
      </div>
      <ToggleRow
        checked={feedforward}
        onChange={(v) => changeSettings({ feedforward: v })}
        label="Velocity feedforward"
        about="Adds the filter's estimate of the object's velocity to the camera command, so the camera moves with the object instead of chasing it. Switch it off and re-run to see the lag: the Live tab then compares the two runs."
      />
      <ChangedMark name="feedforward" />
      <ToggleRow
        checked={fovGovernor}
        onChange={(v) => changeSettings({ fov_governor: v })}
        label="FOV governor"
        about="Scales the commanded twist so the model's footprint stays inside the image margin (LIT-010)."
      />
      <ChangedMark name="fov_governor" />
    </div>
  );
}

/** G8: the static camera guides the tool with the preset's own tuning; nothing to switch here. */
function StaticCameraControls() {
  return (
    <div className="flex flex-col gap-1.5 text-[11px]">
      <div className="flex items-center justify-between">
        <span className="text-fg-muted">Active policy</span>
        <Badge tone="info">PBVS on the tool frame</Badge>
      </div>
      <p className="leading-snug text-fg-muted">
        A static camera measures the part; the tool is driven to its goal above it and finishes on the held
        estimate while the robot hides the part. The camera, the held plate and the occlusion mask are part of
        the scenario: edit them as JSON in the Scenario Editor.
      </p>
    </div>
  );
}

function ToggleRow({
  checked,
  onChange,
  label,
  about,
  disabled = false,
}: {
  checked: boolean;
  onChange: (v: boolean) => void;
  label: string;
  about: string;
  disabled?: boolean;
}) {
  return (
    <div className="flex items-center justify-between gap-2">
      <Switch checked={checked} disabled={disabled} onCheckedChange={onChange} label={label} />
      <Tooltip content={about}>
        <button type="button" className="text-fg-muted hover:text-fg" aria-label={`About ${label}`}>
          <Info className="size-3.5" />
        </button>
      </Tooltip>
    </div>
  );
}

/** G7: the workpiece, from the run on screen (the scenario fixes it). */
function ObjectWorkpieceCard() {
  const asset = useGuidanceStore((s) => s.runData?.object_asset);
  const motion = useGuidanceStore((s) => s.runData?.events?.find((e) => e.kind === "motion")?.label);
  return (
    <div className="flex flex-col gap-0.5 rounded-control border border-line bg-ground/50 px-2.5 py-2 text-[11px]">
      <div className="font-medium text-fg capitalize">{asset?.title ?? "3D workpiece"}</div>
      <div className="text-fg-muted">
        Full CAD mesh on a {asset ? `${(2 * asset.platform.half_x_mm).toFixed(0)} × ${(2 * asset.platform.half_y_mm).toFixed(0)} mm` : ""} carrier
        platform; the tracker matches a simplified edge model.
      </div>
      {motion && <div className="text-fg-muted">{motion}</div>}
    </div>
  );
}

const IGNORED_NOTE = "ignored-settings";

/** The next run takes a whole configuration: why the settings are disabled, and the way back. */
function IgnoredSettings() {
  const { meta } = useScenarioContext();
  const selectScenario = useGuidanceStore((s) => s.selectScenario);
  const running = useGuidanceStore((s) => s.running);
  return (
    <div className="flex flex-col items-start gap-1.5 rounded-control border border-line bg-ground/50 px-2.5 py-2 text-[11px]">
      <p id={IGNORED_NOTE} className="leading-snug text-fg">
        The next run uses a configuration of its own, from the Editor, the Vision Lab or a saved log. The settings
        below have no effect on it and do not show its values.
        {/* A run of the Vision Lab belongs to no scenario of the catalogue. */}
        {!meta && " Choose a scenario to use them."}
      </p>
      {meta && (
        <Button size="sm" variant="secondary" disabled={running} onClick={() => selectScenario(meta.slug)}>
          Run the scenario with its settings
        </Button>
      )}
    </div>
  );
}

export function SetupTab() {
  const { meta, isPoseReach, isLaser, isImageRun, isObjectFollow, isStaticCamera } = useScenarioContext();
  const own = useOwn();
  const seed = useSetting("seed");
  const shapePreset = useSetting("shape_preset");
  const controller = useSetting("controller");
  const boundMpc = useSetting("bound_mpc") ?? false;
  const stereoRig = useSetting("stereo_rig") ?? "";
  const dropoutEnabled = useSetting("dropout_enabled") ?? false;
  const changeSettings = useGuidanceStore((s) => s.changeSettings);
  const ignored = useGuidanceStore((s) => s.activeCustomConfig != null);
  const settings = { disabled: ignored, className: "contents", ...(ignored ? { "aria-describedby": IGNORED_NOTE } : {}) };

  return (
    <div className="flex flex-col gap-3">
      <Section title="Scenario & workpiece">
        <div className="flex flex-col gap-2.5">
          <ScenarioHeaderRow />
          {ignored && <IgnoredSettings />}
          <ChangedSettings />

          <fieldset {...settings} aria-label="Workpiece and seed">
            {isObjectFollow ? (
              <ObjectWorkpieceCard />
            ) : isLaser ? (
              <div className="flex items-center gap-2.5 rounded-control border border-line bg-ground/50 px-2.5 py-2">
                {meta && <ShapeThumbnail shape={shapeFor(meta)} className="h-8 w-11 shrink-0 text-fg" />}
                <div className="min-w-0 text-[11px]">
                  <div className="font-medium text-fg">3D surface with a laser seam</div>
                  {meta && <div className="text-fg-muted">{meta.description}</div>}
                </div>
              </div>
            ) : !isPoseReach ? (
              <div>
                <Field label="Target geometry">
                  {own?.shape_preset === null || !isImageRun ? (
                    <p className="text-[11px] text-fg-muted">A straight edge. A run without images has no other part.</p>
                  ) : (
                    <WorkpieceGrid
                      value={shapePreset}
                      onChange={(v) => changeSettings({ shape_preset: v })}
                    />
                  )}
                </Field>
                <ChangedMark name="shape_preset" />
              </div>
            ) : null}

            <div className="flex items-end gap-2">
              <div className="min-w-0 flex-1">
                <Field label="Seed">
                  <NumberInput
                    value={seed ?? 0}
                    step={1}
                    min={0}
                    max={Number.MAX_SAFE_INTEGER}
                    onValueChange={(v) => changeSettings({ seed: Math.max(0, Math.round(v)) })}
                  />
                </Field>
              </div>
              <Tooltip content="Pick another deterministic seed">
                <Button
                  size="sm"
                  variant="secondary"
                  onClick={() => changeSettings({ seed: ((seed ?? 0) + 1) % 100000 })}
                  aria-label="Next seed"
                >
                  <Shuffle className="size-3.5" />
                </Button>
              </Tooltip>
            </div>
            <ChangedMark name="seed" />
          </fieldset>
        </div>
      </Section>

      <fieldset {...settings} aria-label="Control and perturbations">
        <Section title="Control">
          {isStaticCamera ? (
            <StaticCameraControls />
          ) : isObjectFollow ? (
            <ObjectFollowControls />
          ) : isPoseReach ? (
            <GuidanceLawCompact />
          ) : isLaser ? (
            <div className="flex items-center justify-between text-[11px]">
              <span className="text-fg-muted">Active policy</span>
              <Badge tone="info">6-DOF Surface / Seam</Badge>
            </div>
          ) : (
            <div className="flex flex-col gap-2.5">
              <ChoiceGroup
                ariaLabel="Controller mode"
                value={controller ?? ""}
                options={CONTROLLER_CHOICES}
                onValueChange={(v) => changeSettings({ controller: v })}
                columns={2}
              />
              <ChangedMark name="controller" />
              <ToggleRow
                checked={boundMpc && controller === "contour_closed_loop"}
                disabled={controller !== "contour_closed_loop"}
                onChange={(v) => changeSettings({ bound_mpc: v })}
                label="BoundMPC speed governor"
                about="Slows down before corners so the cross-track error stays inside a corridor, with anti-windup integral action (LIT-009; 30/30 wins, −51 % cross-track RMS at 65 mm/s)."
              />
              <ChangedMark name="bound_mpc" />
            </div>
          )}
          {/* G7 runs one 640 × 480 wrist camera; the server rejects a stereo rig there. */}
          <div className={`mt-2.5 flex-col gap-1.5 ${isObjectFollow ? "hidden" : "flex"}`}>
            <Field as="group" label="Stereo camera rig">
              <ChoiceGroup
                ariaLabel="Stereo camera rig"
                value={stereoRig}
                options={STEREO_CHOICES}
                onValueChange={(v) => changeSettings({ stereo_rig: v })}
                columns={2}
              />
            </Field>
            <ChangedMark name="stereo_rig" />
          </div>
        </Section>

        <Section title="Perturbations">
          {isObjectFollow ? (
            <p className="text-[11px] leading-snug text-fg-muted">
              The object's 6-DoF motion, the occluder and the camera timing are part of the scenario.
              Edit them in the Scenario Editor (the occluder in its JSON section).
            </p>
          ) : isPoseReach ? (
            <div className="flex flex-col gap-2">
              <SliderSetting
                name="calib_mismatch_z_mm"
                label="Hand-eye Z offset (mm)"
                min={-6}
                max={6}
                step={0.5}
                readout={(v) => `${v.toFixed(1)} mm`}
              />
              <PartPoseSettings />
            </div>
          ) : (
            <div className="flex flex-col gap-2.5">
              {own?.motion && own.disturbance_mm == null && (
                <p className="text-[11px] leading-snug text-fg-muted">{own.motion}. A step shift replaces this motion.</p>
              )}
              <SliderSetting
                name="disturbance_mm"
                label="Step shift ΔY (mm)"
                min={-10}
                max={10}
                step={0.5}
                readout={(v) => `${v.toFixed(1)} mm`}
              />
              <SliderSetting
                name="disturbance_yaw_deg"
                label="Step shift Δψ (deg)"
                min={-6}
                max={6}
                step={0.5}
                readout={(v) => `${v.toFixed(1)}°`}
              />
              <SliderSetting
                name="delay_ms"
                label="Transport delay (ms)"
                min={0}
                max={150}
                step={5}
                readout={(v) => `${v.toFixed(0)} ms`}
              />
              <Switch
                checked={dropoutEnabled}
                onCheckedChange={(v) => changeSettings({ dropout_enabled: v })}
                label="Inject occlusion / dropout window"
              />
              <ChangedMark name="dropout_enabled" />
              <SliderSetting
                name="calib_mismatch_mm"
                label="Hand-eye ΔY (mm)"
                min={-5}
                max={5}
                step={0.5}
                readout={(v) => `${v.toFixed(1)} mm`}
              />
              <SliderSetting
                name="calib_mismatch_deg"
                label="Hand-eye Δψ (deg)"
                min={-3}
                max={3}
                step={0.25}
                readout={(v) => `${v.toFixed(2)}°`}
              />
              {isImageRun && !isLaser && <PartPoseSettings />}
            </div>
          )}
        </Section>
      </fieldset>
    </div>
  );
}
