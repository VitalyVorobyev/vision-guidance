import { configFamily, familyFlags, controllerOf, taskOf, withTask } from "../../lib/runFamily";
import { Field, Section, Switch } from "@vitavision/ui";
import type { ControllerMode, ExternalPriorMode, PlanarContourSpec, Surface3dControlConfig } from "../../types/api";
import { useEditorStore } from "../../store/useEditorStore";
import { runnerReads } from "../../lib/runnerReads";
import { ChoiceGroup } from "../ChoiceGroup";
import { NumberField, RangeField, laserOf, type SectionProps } from "./shared";

const CONTROLLER_CHOICES: { value: ControllerMode; label: string }[] = [
  { value: "contour_closed_loop", label: "Contour feedback" },
  { value: "open_loop_baseline", label: "Open loop" },
  { value: "pbvs", label: "PBVS" },
  { value: "ibvs", label: "IBVS" },
];

export function ControlSection({ draft, update }: SectionProps) {
  const family = familyFlags(configFamily(draft));
  return (
    <div className="flex flex-col gap-4">
      {/* A 3D part's follower has settings of its own, which this form does not offer. */}
      {!family.objectFollow && (
        <Section title={family.poseReach ? "Pose-Reach Guidance Law" : "Controller & Acquisition"}>
          <div className="flex flex-col gap-3">
            {family.poseReach ? (
              <PoseReachControl draft={draft} update={update} />
            ) : family.laser ? (
              <LaserControl draft={draft} update={update} />
            ) : (
              <ContourControl draft={draft} update={update} />
            )}
          </div>
        </Section>
      )}

      <Section title="Actuator Limits & Lag">
        <div className="grid grid-cols-2 gap-2">
          <RangeField
            label="Velocity scale"
            value={draft.actuator.velocity_scale}
            scale={100}
            min={10}
            max={100}
            step={5}
            unit="%"
            onChange={(v) =>
              update((c) => ({ ...c, actuator: { ...c.actuator, velocity_scale: v } }))
            }
          />
          <RangeField
            label="Accel scale"
            value={draft.actuator.accel_scale}
            scale={100}
            min={10}
            max={100}
            step={5}
            unit="%"
            onChange={(v) =>
              update((c) => ({ ...c, actuator: { ...c.actuator, accel_scale: v } }))
            }
          />
          <RangeField
            label="Servo lag τ"
            value={draft.actuator.tau_servo_s}
            scale={1000}
            min={0}
            max={120}
            step={5}
            unit="ms"
            onChange={(v) =>
              update((c) => ({ ...c, actuator: { ...c.actuator, tau_servo_s: v } }))
            }
          />
          <NumberField
            label="Cmd delay (steps)"
            value={draft.actuator.command_delay_steps}
            step={1}
            onChange={(v) =>
              update((c) => ({
                ...c,
                actuator: { ...c.actuator, command_delay_steps: v },
              }))
            }
          />
        </div>
      </Section>
    </div>
  );
}

function PoseReachControl({ draft, update }: SectionProps) {
  const reach = taskOf(draft, "pose_reach");
  if (!reach) return null;
  return (
    <>
      <ChoiceGroup<string>
        ariaLabel="Guidance law"
        value={reach.law}
        options={[
          { value: "look_then_move", label: "Look-then-move" },
          { value: "pbvs", label: "PBVS" },
          { value: "ibvs", label: "IBVS" },
          { value: "hybrid_2_5d", label: "2.5D Hybrid" },
        ]}
        onValueChange={(law) =>
          update((c) => withTask(c, { law }))
        }
        columns={2}
      />
      <Switch
        checked={reach.use_estimator}
        onCheckedChange={(v) =>
          update((c) => withTask(c, { use_estimator: v }))
        }
        label="Target pose filter / delay comp"
      />
    </>
  );
}

function ContourControl({ draft, update }: SectionProps) {
  const run = taskOf(draft, "planar_contour");
  const target = taskOf(draft, "set_point");
  const changeTask = useEditorStore((s) => s.changeTask);
  const set = (patch: Partial<PlanarContourSpec["contour"]>) =>
    update((c) => withTask(c, { contour: { ...taskOf(c, "planar_contour")?.contour, ...patch } }));
  return (
    <>
      <ChoiceGroup<ControllerMode>
        ariaLabel="Controller mode"
        value={controllerOf(draft) ?? "contour_closed_loop"}
        options={CONTROLLER_CHOICES.filter(
          ({ value }) => runnerReads(draft).controllers.includes(value) || value === controllerOf(draft),
        )}
        onValueChange={(v) => void changeTask({ controller: v })}
        columns={2}
      />
      {target && (
        <RangeField
          label="Stand-off"
          value={target.height_m}
          scale={1000}
          min={180}
          max={550}
          step={10}
          unit="mm"
          onChange={(v) => update((c) => withTask(c, { height_m: v }))}
        />
      )}
      {run && (<>
      <div className="grid grid-cols-2 gap-2">
        <RangeField
          label="Speed"
          value={run.contour.nominal_speed_m_s}
          scale={1000}
          min={15}
          max={100}
          step={5}
          unit="mm/s"
          onChange={(v) =>
            set({ nominal_speed_m_s: v })
          }
        />
        {run.contour.desired_standoff_m !== undefined && (
          <RangeField
            label="Stand-off"
            value={run.contour.desired_standoff_m}
            scale={1000}
            min={180}
            max={550}
            step={10}
            unit="mm"
            onChange={(v) =>
              set({ desired_standoff_m: v })
            }
          />
        )}
        {run.tool_gap_mm !== undefined && (
          <RangeField
            label="Tool gap"
            value={run.tool_gap_mm}
            min={1}
            max={50}
            step={0.5}
            unit="mm"
            onChange={(v) => update((c) => withTask(c, { tool_gap_mm: v }))}
          />
        )}
        <RangeField
          label="Lateral gain"
          value={run.contour.gain_lateral}
          min={0.5}
          max={10}
          step={0.5}
          unit="/s"
          onChange={(v) =>
            set({ gain_lateral: v })
          }
        />
        <RangeField
          label="Yaw gain"
          value={run.contour.gain_yaw}
          min={0.5}
          max={10}
          step={0.5}
          unit="/s"
          onChange={(v) =>
            set({ gain_yaw: v })
          }
        />
      </div>
      <Switch
        checked={run.contour.use_delay_filter}
        onCheckedChange={(v) =>
          set({ use_delay_filter: v })
        }
        label="Delay-compensating edge filter"
      />
      </>)}
      {runnerReads(draft).image && run && (
        <Field as="group" label="External prior mode">
          <ChoiceGroup<ExternalPriorMode["mode"]>
            ariaLabel="External prior mode"
            value={run.external_prior_mode.mode}
            options={[
              { value: "otsu", label: "Classical Otsu" },
              { value: "coarse_mask_only", label: "Coarse prior" },
              { value: "hybrid_subpixel_from_prior", label: "Hybrid subpixel" },
              { value: "straight_line", label: "Straight line" },
            ]}
            onValueChange={(m) => {
              const modeObj: ExternalPriorMode =
                m === "coarse_mask_only"
                  ? { mode: "coarse_mask_only" }
                  : m === "hybrid_subpixel_from_prior"
                    ? { mode: "hybrid_subpixel_from_prior" }
                    : m === "straight_line"
                      ? { mode: "straight_line" }
                      : { mode: "otsu" };
              update((c) => withTask(c, { external_prior_mode: modeObj }));
            }}
            columns={2}
          />
        </Field>
      )}
    </>
  );
}

/** The settings of the seam follower. */
function LaserControl({ draft, update }: SectionProps) {
  const control = laserOf(draft).control;
  const set = (patch: Partial<Surface3dControlConfig>) =>
    update((c) => {
      const laser = laserOf(c);
      return withTask(c, { laser: { ...laser, control: { ...laser.control, ...patch } } });
    });
  const mm_s = (v: number) => Number((v * 1000).toPrecision(6));
  return (
    <>
      <div className="grid grid-cols-2 gap-2">
        <RangeField
          label="Speed"
          value={control.nominal_speed_m_s}
          scale={1000}
          min={10}
          max={100}
          step={1}
          unit="mm/s"
          onChange={(v) => set({ nominal_speed_m_s: v })}
        />
        {control.desired_standoff_m !== undefined && (
          <RangeField
            label="Stand-off"
            value={control.desired_standoff_m}
            scale={1000}
            min={180}
            max={550}
            step={10}
            unit="mm"
            onChange={(v) => set({ desired_standoff_m: v })}
          />
        )}
        {control.tool_lookahead_m !== undefined && (
          <RangeField
            label="Tool look-ahead"
            value={control.tool_lookahead_m}
            scale={1000}
            min={0}
            max={40}
            step={2}
            unit="mm"
            onChange={(v) => set({ tool_lookahead_m: v })}
          />
        )}
        {runnerReads(draft).laserWatchdog && (
          <RangeField
            label="Watchdog px limit"
            value={control.watchdog_max_residual_px}
            min={1}
            max={10}
            step={0.5}
            unit="px"
            onChange={(v) => set({ watchdog_max_residual_px: v })}
          />
        )}
      </div>
      <Switch
        checked={control.adaptive_speed_enabled}
        onCheckedChange={(v) => set({ adaptive_speed_enabled: v })}
        label="Adaptive speed from groove area"
      />
      {control.adaptive_speed_enabled && (
        <p className="text-[11px] leading-snug text-fg-muted">
          The speed above is scaled by the groove's measured cross-section and kept within{" "}
          {mm_s(control.min_speed_m_s)}–{mm_s(control.max_speed_m_s)} mm/s.
        </p>
      )}
      {runnerReads(draft).laserSearch && (
        <Switch
          checked={control.search_enabled}
          onCheckedChange={(v) => set({ search_enabled: v })}
          label="Enable blind / approach acquisition phase"
        />
      )}
    </>
  );
}
