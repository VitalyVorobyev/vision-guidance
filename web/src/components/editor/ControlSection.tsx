import { configFamily, familyFlags } from "../../lib/runFamily";
import { Field, NumberInput, Section, Slider, Switch } from "@vitavision/ui";
import type { ControllerMode, ExternalPriorMode } from "../../types/api";
import { ChoiceGroup } from "../ChoiceGroup";
import { defaultLaserConfig, type SectionProps } from "./shared";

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
                <Field label="Speed">
                  <Slider
                    value={Math.round(draft.contour.nominal_speed_m_s * 1000)}
                    min={15}
                    max={100}
                    step={5}
                    readout={`${Math.round(draft.contour.nominal_speed_m_s * 1000)} mm/s`}
                    onValueChange={(v) =>
                      update((c) => ({
                        ...c,
                        contour: { ...c.contour, nominal_speed_m_s: v / 1000 },
                      }))
                    }
                  />
                </Field>
                <Field label="Stand-off">
                  <Slider
                    value={Math.round(draft.contour.desired_standoff_m * 1000)}
                    min={180}
                    max={550}
                    step={10}
                    readout={`${Math.round(draft.contour.desired_standoff_m * 1000)} mm`}
                    onValueChange={(v) =>
                      update((c) => ({
                        ...c,
                        contour: { ...c.contour, desired_standoff_m: v / 1000 },
                      }))
                    }
                  />
                </Field>
                <Field label="Lateral gain">
                  <Slider
                    value={draft.contour.gain_lateral}
                    min={0.5}
                    max={10}
                    step={0.5}
                    readout={`${draft.contour.gain_lateral.toFixed(1)} /s`}
                    onValueChange={(v) =>
                      update((c) => ({ ...c, contour: { ...c.contour, gain_lateral: v } }))
                    }
                  />
                </Field>
                <Field label="Yaw gain">
                  <Slider
                    value={draft.contour.gain_yaw}
                    min={0.5}
                    max={10}
                    step={0.5}
                    readout={`${draft.contour.gain_yaw.toFixed(1)} /s`}
                    onValueChange={(v) =>
                      update((c) => ({ ...c, contour: { ...c.contour, gain_yaw: v } }))
                    }
                  />
                </Field>
              </div>
              {isLaser && (
                <div className="flex flex-col gap-3 border-t border-line pt-2">
                  <div className="grid grid-cols-2 gap-2">
                    <Field label="Tool look-ahead">
                      <Slider
                        value={Math.round((draft.laser ?? defaultLaserConfig(draft)).control.tool_lookahead_m * 1000)}
                        min={0}
                        max={40}
                        step={2}
                        readout={`${Math.round((draft.laser ?? defaultLaserConfig(draft)).control.tool_lookahead_m * 1000)} mm`}
                        onValueChange={(v) =>
                          update((c) => {
                            const l = defaultLaserConfig(c);
                            return { ...c, laser: { ...l, control: { ...l.control, tool_lookahead_m: v / 1000 } } };
                          })
                        }
                      />
                    </Field>
                    <Field label="Watchdog px limit">
                      <Slider
                        value={(draft.laser ?? defaultLaserConfig(draft)).control.watchdog_max_residual_px}
                        min={1}
                        max={10}
                        step={0.5}
                        readout={`${(draft.laser ?? defaultLaserConfig(draft)).control.watchdog_max_residual_px.toFixed(1)} px`}
                        onValueChange={(v) =>
                          update((c) => {
                            const l = defaultLaserConfig(c);
                            return { ...c, laser: { ...l, control: { ...l.control, watchdog_max_residual_px: v } } };
                          })
                        }
                      />
                    </Field>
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
          <Field label="Velocity scale">
            <Slider
              value={Math.round(draft.actuator.velocity_scale * 100)}
              min={10}
              max={100}
              step={5}
              readout={`${Math.round(draft.actuator.velocity_scale * 100)}%`}
              onValueChange={(v) =>
                update((c) => ({ ...c, actuator: { ...c.actuator, velocity_scale: v / 100 } }))
              }
            />
          </Field>
          <Field label="Accel scale">
            <Slider
              value={Math.round(draft.actuator.accel_scale * 100)}
              min={10}
              max={100}
              step={5}
              readout={`${Math.round(draft.actuator.accel_scale * 100)}%`}
              onValueChange={(v) =>
                update((c) => ({ ...c, actuator: { ...c.actuator, accel_scale: v / 100 } }))
              }
            />
          </Field>
          <Field label="Servo lag τ">
            <Slider
              value={Math.round(draft.actuator.tau_servo_s * 1000)}
              min={0}
              max={120}
              step={5}
              readout={`${Math.round(draft.actuator.tau_servo_s * 1000)} ms`}
              onValueChange={(v) =>
                update((c) => ({ ...c, actuator: { ...c.actuator, tau_servo_s: v / 1000 } }))
              }
            />
          </Field>
          <Field label="Cmd delay (steps)">
            <NumberInput
              value={draft.actuator.command_delay_steps}
              min={0}
              max={10}
              step={1}
              onValueChange={(v) =>
                update((c) => ({
                  ...c,
                  actuator: { ...c.actuator, command_delay_steps: Math.max(0, Math.round(v)) },
                }))
              }
            />
          </Field>
        </div>
      </Section>
    </div>
  );
}
