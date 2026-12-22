import { useState } from "react";
import type { SectionProps } from "./shared";
import { Button, Field, NumberInput, Section } from "@vitavision/ui";
import { api } from "../../api/client";
import { errorMessages } from "../../lib/apiError";
import { PLATFORM_FIELDS, motionChoices, sceneKind } from "../../lib/editorScene";
import type { Motion6Dof, ObjectMotion } from "../../types/api";
import { ChoiceGroup } from "../ChoiceGroup";
import { ErrorCallout } from "../ErrorCallout";

type MotionType = ObjectMotion["type"];

const MOTION_LABELS: Record<MotionType, string> = {
  static: "Static",
  step_shift: "Step shift",
  constant_velocity: "Const vel",
  sinusoidal: "Sinusoid",
  rigid6_dof: "6-DoF platform",
};

/** What a newly chosen motion starts with. */
const NEW_MOTION: Record<Exclude<MotionType, "rigid6_dof">, ObjectMotion> = {
  static: { type: "static" },
  step_shift: { type: "step_shift", at_s: 1.5, delta_x_mm: 0, delta_y_mm: 4.5, delta_yaw_deg: 2 },
  constant_velocity: { type: "constant_velocity", vx_mm_s: 0, vy_mm_s: 6, omega_deg_s: 1.5 },
  sinusoidal: { type: "sinusoidal", amp_y_mm: 4, freq_hz: 0.6, start_s: 0.5 },
};

/** The platform's settings. No limits here: the server's answer names what it refuses. */
function PlatformMotionFields({ motion, update }: { motion: Motion6Dof; update: SectionProps["update"] }) {
  return (
    <div className="grid grid-cols-3 gap-2">
      {PLATFORM_FIELDS.map(({ key, label, step }) => (
        <Field key={key} label={label}>
          <NumberInput
            // A setting the JSON leaves out: the server uses its default.
            value={motion[key] ?? null}
            step={step}
            onValueChange={(v) =>
              update((c) =>
                c.object_motion.type === "rigid6_dof"
                  ? { ...c, object_motion: { ...c.object_motion, [key]: v } }
                  : c,
              )
            }
          />
        </Field>
      ))}
    </div>
  );
}

/** A 3D part whose motion is not a platform motion cannot run: offer the preset's own motion. */
function RestoreMotion({ draft, update }: SectionProps) {
  const [problem, setProblem] = useState<string[] | null>(null);
  const restore = async () => {
    setProblem(null);
    try {
      const { object_motion } = await api.scenarioConfig(draft.id);
      if (object_motion.type !== "rigid6_dof") {
        throw new Error(`The preset ${draft.id} has no platform motion. Set object_motion in the JSON section.`);
      }
      update((c) => (c.id === draft.id ? { ...c, object_motion } : c));
    } catch (err) {
      setProblem(errorMessages(err));
    }
  };
  return (
    <ErrorCallout
      tone="warning"
      title="This motion does not work for a 3D part"
      messages={problem ?? [`A 3D part moves with its platform, but this configuration says "${draft.object_motion.type}".`]}
      actions={
        <Button size="sm" variant="secondary" onClick={() => void restore()}>
          Use the scenario's own motion
        </Button>
      }
    />
  );
}

export function WorkpieceMotionSection({ draft, update }: SectionProps) {
  const isObject = sceneKind(draft) === "object";
  return (
    <Section title="Workpiece Motion / Disturbance">
      <div className="flex flex-col gap-3">
        {isObject ? (
          <p className="text-[11px] leading-snug text-fg-muted">
            The part rides on a platform that drifts, turns, wobbles and heaves; set all to zero for
            a part at rest.
          </p>
        ) : (
          <ChoiceGroup<MotionType>
            ariaLabel="Workpiece motion"
            value={draft.object_motion.type}
            options={motionChoices(draft).map((value) => ({ value, label: MOTION_LABELS[value] }))}
            onValueChange={(kind) => {
              if (kind === draft.object_motion.type || kind === "rigid6_dof") return;
              update((c) => ({ ...c, object_motion: NEW_MOTION[kind] }));
            }}
            columns={2}
          />
        )}
        {isObject && draft.object_motion.type !== "rigid6_dof" && (
          <RestoreMotion draft={draft} update={update} />
        )}
        {draft.object_motion.type === "rigid6_dof" && (
          <PlatformMotionFields motion={draft.object_motion} update={update} />
        )}
        {draft.object_motion.type === "step_shift" && (
          <div className="grid grid-cols-3 gap-2">
            <Field label="At (s)">
              <NumberInput
                value={draft.object_motion.at_s}
                min={0}
                max={draft.duration_s}
                step={0.1}
                onValueChange={(v) =>
                  update((c) =>
                    c.object_motion.type === "step_shift"
                      ? { ...c, object_motion: { ...c.object_motion, at_s: v } }
                      : c,
                  )
                }
              />
            </Field>
            <Field label="ΔY (mm)">
              <NumberInput
                value={draft.object_motion.delta_y_mm}
                min={-25}
                max={25}
                step={0.5}
                onValueChange={(v) =>
                  update((c) =>
                    c.object_motion.type === "step_shift"
                      ? { ...c, object_motion: { ...c.object_motion, delta_y_mm: v } }
                      : c,
                  )
                }
              />
            </Field>
            <Field label="ΔYaw (°)">
              <NumberInput
                value={draft.object_motion.delta_yaw_deg}
                min={-25}
                max={25}
                step={0.5}
                onValueChange={(v) =>
                  update((c) =>
                    c.object_motion.type === "step_shift"
                      ? { ...c, object_motion: { ...c.object_motion, delta_yaw_deg: v } }
                      : c,
                  )
                }
              />
            </Field>
          </div>
        )}
        {draft.object_motion.type === "constant_velocity" && (
          <div className="grid grid-cols-3 gap-2">
            <Field label="Vx (mm/s)">
              <NumberInput
                value={draft.object_motion.vx_mm_s}
                min={-40}
                max={40}
                step={1}
                onValueChange={(v) =>
                  update((c) =>
                    c.object_motion.type === "constant_velocity"
                      ? { ...c, object_motion: { ...c.object_motion, vx_mm_s: v } }
                      : c,
                  )
                }
              />
            </Field>
            <Field label="Vy (mm/s)">
              <NumberInput
                value={draft.object_motion.vy_mm_s}
                min={-40}
                max={40}
                step={1}
                onValueChange={(v) =>
                  update((c) =>
                    c.object_motion.type === "constant_velocity"
                      ? { ...c, object_motion: { ...c.object_motion, vy_mm_s: v } }
                      : c,
                  )
                }
              />
            </Field>
            <Field label="ω (°/s)">
              <NumberInput
                value={draft.object_motion.omega_deg_s}
                min={-30}
                max={30}
                step={0.5}
                onValueChange={(v) =>
                  update((c) =>
                    c.object_motion.type === "constant_velocity"
                      ? { ...c, object_motion: { ...c.object_motion, omega_deg_s: v } }
                      : c,
                  )
                }
              />
            </Field>
          </div>
        )}
        {draft.object_motion.type === "sinusoidal" && (
          <div className="grid grid-cols-3 gap-2">
            <Field label="Amp Y (mm)">
              <NumberInput
                value={draft.object_motion.amp_y_mm}
                min={0}
                max={25}
                step={0.5}
                onValueChange={(v) =>
                  update((c) =>
                    c.object_motion.type === "sinusoidal"
                      ? { ...c, object_motion: { ...c.object_motion, amp_y_mm: v } }
                      : c,
                  )
                }
              />
            </Field>
            <Field label="Freq (Hz)">
              <NumberInput
                value={draft.object_motion.freq_hz}
                min={0.05}
                max={5}
                step={0.05}
                onValueChange={(v) =>
                  update((c) =>
                    c.object_motion.type === "sinusoidal"
                      ? { ...c, object_motion: { ...c.object_motion, freq_hz: v } }
                      : c,
                  )
                }
              />
            </Field>
            <Field label="Start (s)">
              <NumberInput
                value={draft.object_motion.start_s}
                min={0}
                max={draft.duration_s}
                step={0.1}
                onValueChange={(v) =>
                  update((c) =>
                    c.object_motion.type === "sinusoidal"
                      ? { ...c, object_motion: { ...c.object_motion, start_s: v } }
                      : c,
                  )
                }
              />
            </Field>
          </div>
        )}
      </div>
    </Section>
  );
}
