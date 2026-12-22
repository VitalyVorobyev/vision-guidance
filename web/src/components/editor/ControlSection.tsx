import { configFamily, familyFlags } from "../../lib/runFamily";
import { Field, Section, Switch } from "@vitavision/ui";
import type { ControllerMode, ExternalPriorMode } from "../../types/api";
import { ChoiceGroup } from "../ChoiceGroup";
import { NumberField, RangeField, defaultLaserConfig, type SectionProps } from "./shared";

const CONTROLLER_CHOICES: { value: ControllerMode; label: string }[] = [
  { value: "contour_closed_loop", label: "Contour feedback" },
  { value: "open_loop_baseline", label: "Open loop" },
  { value: "pbvs", label: "PBVS" },
  { value: "ibvs", label: "IBVS" },
];

export function ControlSection({ draft, update }: SectionProps) {
  const isPoseReach = familyFlags(configFamily(draft)).poseReach;
  const isLaser = familyFlags(configFamily(draft)).laser;

  return (
    <div className="flex flex-col gap-4">
      <Section title={isPoseReach ? "Pose-Reach Guidance Law" : "Controller & Acquisition"}>
        <div className="flex flex-col gap-3">
          {isPoseReach && draft.pose_reach ? (
            <>
              <ChoiceGroup<string>
                ariaLabel="Guidance law"
                value={draft.pose_reach.law}
                options={[
                  { value: "look_then_move", label: "Look-then-move" },
                  { value: "pbvs", label: "PBVS" },
                  { value: "ibvs", label: "IBVS" },
                  { value: "hybrid_2_5d", label: "2.5D Hybrid" },
                ]}
                onValueChange={(law) =>
                  update((c) =>
                    c.pose_reach ? { ...c, pose_reach: { ...c.pose_reach, law } } : c,
                  )
                }
                columns={2}
              />
              <Switch
                checked={draft.pose_reach.use_estimator}
                onCheckedChange={(v) =>
                  update((c) =>
                    c.pose_reach
                      ? { ...c, pose_reach: { ...c.pose_reach, use_estimator: v } }
                      : c,
                  )
                }
                label="Target pose filter / delay comp"
              />
            </>
          ) : (
            <>
              {!isLaser && (
                <ChoiceGroup<ControllerMode>
                  ariaLabel="Controller mode"
                  value={draft.controller}
                  options={CONTROLLER_CHOICES}
                  onValueChange={(v) => update((c) => ({ ...c, controller: v }))}
                  columns={2}
                />
              )}
              <div className="grid grid-cols-2 gap-2">
                <RangeField
                  label="Speed"
                  value={draft.contour.nominal_speed_m_s}
                  scale={1000}
                  min={15}
                  max={100}
                  step={5}
                  unit="mm/s"
                  onChange={(v) =>
                    update((c) => ({
                      ...c,
                      contour: { ...c.contour, nominal_speed_m_s: v },
                    }))
                  }
                />
                <RangeField
                  label="Stand-off"
                  value={draft.contour.desired_standoff_m}
                  scale={1000}
                  min={180}
                  max={550}
                  step={10}
                  unit="mm"
                  onChange={(v) =>
                    update((c) => ({
                      ...c,
                      contour: { ...c.contour, desired_standoff_m: v },
                    }))
                  }
                />
                <RangeField
                  label="Lateral gain"
                  value={draft.contour.gain_lateral}
                  min={0.5}
                  max={10}
                  step={0.5}
                  unit="/s"
                  onChange={(v) =>
                    update((c) => ({ ...c, contour: { ...c.contour, gain_lateral: v } }))
                  }
                />
                <RangeField
                  label="Yaw gain"
                  value={draft.contour.gain_yaw}
                  min={0.5}
                  max={10}
                  step={0.5}
                  unit="/s"
                  onChange={(v) =>
                    update((c) => ({ ...c, contour: { ...c.contour, gain_yaw: v } }))
                  }
                />
              </div>
              {isLaser && (
                <div className="flex flex-col gap-3 border-t border-line pt-2">
                  <div className="grid grid-cols-2 gap-2">
                    <RangeField
                      label="Tool look-ahead"
                      value={(draft.laser ?? defaultLaserConfig(draft)).control.tool_lookahead_m}
                      scale={1000}
                      min={0}
                      max={40}
                      step={2}
                      unit="mm"
                      onChange={(v) =>
                        update((c) => {
                          const l = defaultLaserConfig(c);
                          return { ...c, laser: { ...l, control: { ...l.control, tool_lookahead_m: v } } };
                        })
                      }
                    />
                    <RangeField
                      label="Watchdog px limit"
                      value={(draft.laser ?? defaultLaserConfig(draft)).control.watchdog_max_residual_px}
                      min={1}
                      max={10}
                      step={0.5}
                      unit="px"
                      onChange={(v) =>
                        update((c) => {
                          const l = defaultLaserConfig(c);
                          return { ...c, laser: { ...l, control: { ...l.control, watchdog_max_residual_px: v } } };
                        })
                      }
                    />
                  </div>
                  <Switch
                    checked={(draft.laser ?? defaultLaserConfig(draft)).control.adaptive_speed_enabled}
                    onCheckedChange={(v) =>
                      update((c) => {
                        const l = defaultLaserConfig(c);
                        return { ...c, laser: { ...l, control: { ...l.control, adaptive_speed_enabled: v } } };
                      })
                    }
                    label="Adaptive speed from groove area"
                  />
                  <Switch
                    checked={(draft.laser ?? defaultLaserConfig(draft)).control.search_enabled}
                    onCheckedChange={(v) =>
                      update((c) => {
                        const l = defaultLaserConfig(c);
                        return { ...c, laser: { ...l, control: { ...l.control, search_enabled: v } } };
                      })
                    }
                    label="Enable blind / approach acquisition phase"
                  />
                </div>
              )}
              {!isLaser && (
                <>
                  <Switch
                    checked={draft.contour.use_delay_filter}
                    onCheckedChange={(v) =>
                      update((c) => ({
                        ...c,
                        contour: { ...c.contour, use_delay_filter: v },
                      }))
                    }
                    label="Delay-compensating edge filter"
                  />
                  <Field as="group" label="External prior mode">
                    <ChoiceGroup<ExternalPriorMode["mode"]>
                      ariaLabel="External prior mode"
                      value={draft.external_prior_mode.mode}
                      options={[
                        { value: "otsu", label: "Classical Otsu" },
                        { value: "coarse_mask_only", label: "Coarse prior" },
                        { value: "hybrid_subpixel_from_prior", label: "Hybrid subpixel" },
                      ]}
                      onValueChange={(m) => {
                        const modeObj: ExternalPriorMode =
                          m === "coarse_mask_only"
                            ? { mode: "coarse_mask_only" }
                            : m === "hybrid_subpixel_from_prior"
                              ? { mode: "hybrid_subpixel_from_prior" }
                              : { mode: "otsu" };
                        update((c) => ({ ...c, external_prior_mode: modeObj }));
                      }}
                      columns={3}
                    />
                  </Field>
                </>
              )}
            </>
          )}
        </div>
      </Section>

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
