import { Badge, Button, Field, NumberInput, Section, Slider, Switch, Tooltip } from "@vitavision/ui";
import { Info, Shuffle, SlidersHorizontal } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { useEditorStore } from "../store/useEditorStore";
import { FIDELITY_NAME, FIDELITY_TAG, experimentOf, shortTitle } from "../lib/scenarioBrowser";
import { useViewStore } from "../store/useViewStore";
import { lawColour } from "../lib/poseReach";
import { familyFlags, scenarioFamily, staticCameraScenario } from "../lib/runFamily";
import type { ControllerMode, ShapePreset, StereoRigMode } from "../types/api";
import { onRadioKeyDown, radioTabStop } from "../lib/radioKeys";
import { ChoiceGroup, type ChoiceOption } from "./ChoiceGroup";
import { ShapeThumbnail, type WorkpieceShapeKind } from "./WorkpieceGlyph";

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
  disabled,
  onChange,
}: {
  value: ShapePreset;
  disabled: boolean;
  onChange: (v: ShapePreset) => void;
}) {
  const tabStop = radioTabStop(SHAPE_CHOICES, value);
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
            disabled={disabled}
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
  const guidanceLaw = useGuidanceStore((s) => s.guidanceLaw);
  const useEstimator = useGuidanceStore((s) => s.useEstimator);
  const fovGovernor = useGuidanceStore((s) => s.fovGovernor);
  const setParams = useGuidanceStore((s) => s.setParams);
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
              onClick={() => setParams({ guidanceLaw: l.id })}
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
      <div className="flex items-center justify-between gap-2">
        <Switch
          checked={useEstimator && canFilter}
          disabled={!canFilter}
          onCheckedChange={(v) => setParams({ useEstimator: v })}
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
      <ToggleRow
        checked={fovGovernor}
        onChange={(v) => setParams({ fovGovernor: v })}
        label="FOV governor"
        about="Scales the commanded twist so the model points stay inside the image margin (LIT-010)."
      />
    </div>
  );
}

/** G7: the follower's two switches. Everything else about the run comes from the scenario. */
function ObjectFollowControls() {
  const feedforward = useGuidanceStore((s) => s.feedforward);
  const fovGovernor = useGuidanceStore((s) => s.fovGovernor);
  const setParams = useGuidanceStore((s) => s.setParams);
  return (
    <div className="flex flex-col gap-2.5">
      <div className="flex items-center justify-between text-[11px]">
        <span className="text-fg-muted">Active policy</span>
        <Badge tone="info">6-DoF object follower</Badge>
      </div>
      <ToggleRow
        checked={feedforward}
        onChange={(v) => setParams({ feedforward: v })}
        label="Velocity feedforward"
        about="Adds the filter's estimate of the object's velocity to the camera command, so the camera moves with the object instead of chasing it. Switch it off and re-run to see the lag: the Live tab then compares the two runs."
      />
      <ToggleRow
        checked={fovGovernor}
        onChange={(v) => setParams({ fovGovernor: v })}
        label="FOV governor"
        about="Scales the commanded twist so the model's footprint stays inside the image margin (LIT-010)."
      />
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
  const { isPoseReach, isLaser, isImageRun, isObjectFollow, isStaticCamera } = useScenarioContext();
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const runSeed = useGuidanceStore((s) => s.runData?.log.seed);
  const seedTouched = useGuidanceStore((s) => s.seedTouched);
  const seed = useGuidanceStore((s) => s.seed);
  const shapePreset = useGuidanceStore((s) => s.shapePreset);
  const controllerOverride = useGuidanceStore((s) => s.controllerOverride);
  const boundMpc = useGuidanceStore((s) => s.boundMpc);
  const disturbanceMm = useGuidanceStore((s) => s.disturbanceMm);
  const disturbanceYawDeg = useGuidanceStore((s) => s.disturbanceYawDeg);
  const delayMs = useGuidanceStore((s) => s.delayMs);
  const delayTouched = useGuidanceStore((s) => s.delayTouched);
  const dropoutEnabled = useGuidanceStore((s) => s.dropoutEnabled);
  const calibMismatchMm = useGuidanceStore((s) => s.calibMismatchMm);
  const calibMismatchDeg = useGuidanceStore((s) => s.calibMismatchDeg);
  const calibMismatchZMm = useGuidanceStore((s) => s.calibMismatchZMm);
  const stereoRig = useGuidanceStore((s) => s.stereoRig);
  const partElevationMm = useGuidanceStore((s) => s.partElevationMm);
  const partTiltRollDeg = useGuidanceStore((s) => s.partTiltRollDeg);
  const partTiltPitchDeg = useGuidanceStore((s) => s.partTiltPitchDeg);
  const setParams = useGuidanceStore((s) => s.setParams);
  const ignored = useGuidanceStore((s) => s.activeCustomConfig != null);
  const settings = { disabled: ignored, className: "contents", ...(ignored ? { "aria-describedby": IGNORED_NOTE } : {}) };

  const laserSurfaceShape: WorkpieceShapeKind = activeScenario.includes("curved")
    ? "cylindrical_fillet"
    : "tilted_plane";
  const showsRunSeed = (isPoseReach || isObjectFollow) && !seedTouched;
  const displayedSeed = showsRunSeed && runSeed != null && Number.isSafeInteger(runSeed) ? runSeed : seed;

  return (
    <div className="flex flex-col gap-3">
      <Section title="Scenario & workpiece">
        <div className="flex flex-col gap-2.5">
          <ScenarioHeaderRow />
          {ignored && <IgnoredSettings />}

          <fieldset {...settings} aria-label="Workpiece and seed">
            {isObjectFollow ? (
              <ObjectWorkpieceCard />
            ) : isLaser ? (
              <div className="flex items-center gap-2.5 rounded-control border border-line bg-ground/50 px-2.5 py-2">
                <ShapeThumbnail shape={laserSurfaceShape} className="h-8 w-11 shrink-0 text-fg" />
                <div className="min-w-0 text-[11px]">
                  <div className="font-medium text-fg">
                    {laserSurfaceShape === "cylindrical_fillet"
                      ? "Cylindrical arch V-groove (R = 280 mm)"
                      : "Tilted planar V-groove (9° / −10°)"}
                  </div>
                  <div className="text-fg-muted">3D triangulated laser seam surface</div>
                </div>
              </div>
            ) : !isPoseReach ? (
              <Field label="Target geometry">
                <WorkpieceGrid
                  value={shapePreset}
                  disabled={!isImageRun}
                  onChange={(v) => setParams({ shapePreset: v })}
                />
              </Field>
            ) : null}

            <div className="flex items-end gap-2">
              <div className="min-w-0 flex-1">
                <Field label="Seed">
                  <NumberInput
                    value={displayedSeed}
                    step={1}
                    min={0}
                    max={999999}
                    onValueChange={(v) => setParams({ seed: Math.max(0, Math.round(v)) })}
                  />
                </Field>
              </div>
              <Tooltip content="Pick another deterministic seed">
                <Button
                  size="sm"
                  variant="secondary"
                  onClick={() => setParams({ seed: (displayedSeed + 1) % 100000 })}
                  aria-label="Next seed"
                >
                  <Shuffle className="size-3.5" />
                </Button>
              </Tooltip>
            </div>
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
                value={controllerOverride}
                options={CONTROLLER_CHOICES}
                onValueChange={(v) => setParams({ controllerOverride: v })}
                columns={2}
              />
              <ToggleRow
                checked={boundMpc && controllerOverride === "contour_closed_loop"}
                disabled={controllerOverride !== "contour_closed_loop"}
                onChange={(v) => setParams({ boundMpc: v })}
                label="BoundMPC speed governor"
                about="Slows down before corners so the cross-track error stays inside a corridor, with anti-windup integral action (LIT-009; 30/30 wins, −51 % cross-track RMS at 65 mm/s)."
              />
            </div>
          )}
          {/* G7 runs one 640 × 480 wrist camera; the server rejects a stereo rig there. */}
          <div className={`mt-2.5 flex-col gap-1.5 ${isObjectFollow ? "hidden" : "flex"}`}>
            <Field as="group" label="Stereo camera rig">
              <ChoiceGroup
                ariaLabel="Stereo camera rig"
                value={stereoRig}
                options={STEREO_CHOICES}
                onValueChange={(v) => setParams({ stereoRig: v })}
                columns={2}
              />
            </Field>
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
              <Field label="Extra hand-eye Z offset (mm)">
                <Slider
                  disabled={ignored}
                  value={calibMismatchZMm}
                  min={-6}
                  max={6}
                  step={0.5}
                  readout={`${calibMismatchZMm.toFixed(1)} mm`}
                  onValueChange={(v) => setParams({ calibMismatchZMm: v })}
                />
              </Field>
              <Field label="Part elevation (mm)">
                <Slider
                  disabled={ignored}
                  value={partElevationMm}
                  min={-20}
                  max={120}
                  step={5}
                  readout={`${partElevationMm.toFixed(0)} mm`}
                  onValueChange={(v) => setParams({ partElevationMm: v })}
                />
              </Field>
              <Field label="Part roll (°)">
                <Slider
                  disabled={ignored}
                  value={partTiltRollDeg}
                  min={-15}
                  max={15}
                  step={1}
                  readout={`${partTiltRollDeg.toFixed(0)}°`}
                  onValueChange={(v) => setParams({ partTiltRollDeg: v })}
                />
              </Field>
              <Field label="Part pitch (°)">
                <Slider
                  disabled={ignored}
                  value={partTiltPitchDeg}
                  min={-15}
                  max={15}
                  step={1}
                  readout={`${partTiltPitchDeg.toFixed(0)}°`}
                  onValueChange={(v) => setParams({ partTiltPitchDeg: v })}
                />
              </Field>
            </div>
          ) : (
            <div className="flex flex-col gap-2.5">
              <Field label="Step shift ΔY (mm)">
                <Slider
                  disabled={ignored}
                  value={disturbanceMm}
                  min={-10}
                  max={10}
                  step={0.5}
                  readout={`${disturbanceMm.toFixed(1)} mm`}
                  onValueChange={(v) => setParams({ disturbanceMm: v })}
                />
              </Field>
              <Field label="Step shift Δψ (deg)">
                <Slider
                  disabled={ignored}
                  value={disturbanceYawDeg}
                  min={-6}
                  max={6}
                  step={0.5}
                  readout={`${disturbanceYawDeg.toFixed(1)}°`}
                  onValueChange={(v) => setParams({ disturbanceYawDeg: v })}
                />
              </Field>
              <Field label="Transport delay (ms)">
                <Slider
                  disabled={ignored}
                  value={delayMs}
                  min={0}
                  max={150}
                  step={5}
                  readout={delayTouched ? `${delayMs.toFixed(0)} ms` : "of the scenario"}
                  onValueChange={(v) => setParams({ delayMs: v })}
                />
              </Field>
              <Switch
                checked={dropoutEnabled}
                onCheckedChange={(v) => setParams({ dropoutEnabled: v })}
                label="Inject occlusion / dropout window"
              />
              <Field label="Hand-eye ΔY (mm)">
                <Slider
                  disabled={ignored}
                  value={calibMismatchMm}
                  min={-5}
                  max={5}
                  step={0.5}
                  readout={`${calibMismatchMm.toFixed(1)} mm`}
                  onValueChange={(v) => setParams({ calibMismatchMm: v })}
                />
              </Field>
              <Field label="Hand-eye Δψ (deg)">
                <Slider
                  disabled={ignored}
                  value={calibMismatchDeg}
                  min={-3}
                  max={3}
                  step={0.25}
                  readout={`${calibMismatchDeg.toFixed(2)}°`}
                  onValueChange={(v) => setParams({ calibMismatchDeg: v })}
                />
              </Field>
              {isImageRun && !isLaser && (
                <>
                  <Field label="Part elevation (mm)">
                    <Slider
                      disabled={ignored}
                      value={partElevationMm}
                      min={-20}
                      max={120}
                      step={5}
                      readout={`${partElevationMm.toFixed(0)} mm`}
                      onValueChange={(v) => setParams({ partElevationMm: v })}
                    />
                  </Field>
                  <Field label="Part roll (°)">
                    <Slider
                      disabled={ignored}
                      value={partTiltRollDeg}
                      min={-15}
                      max={15}
                      step={1}
                      readout={`${partTiltRollDeg.toFixed(0)}°`}
                      onValueChange={(v) => setParams({ partTiltRollDeg: v })}
                    />
                  </Field>
                  <Field label="Part pitch (°)">
                    <Slider
                      disabled={ignored}
                      value={partTiltPitchDeg}
                      min={-15}
                      max={15}
                      step={1}
                      readout={`${partTiltPitchDeg.toFixed(0)}°`}
                      onValueChange={(v) => setParams({ partTiltPitchDeg: v })}
                    />
                  </Field>
                </>
              )}
            </div>
          )}
        </Section>
      </fieldset>
    </div>
  );
}
