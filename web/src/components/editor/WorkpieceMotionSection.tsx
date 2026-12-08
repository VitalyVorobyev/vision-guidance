import type { SectionProps } from "./shared";
import { Field, NumberInput, Section } from "@vitavision/ui";
import type { ObjectMotion } from "../../types/api";
import { ChoiceGroup } from "../ChoiceGroup";

export function WorkpieceMotionSection({ draft, update }: SectionProps) {
  return (
    <Section title="Workpiece Motion / Disturbance">
      <div className="flex flex-col gap-3">
        <ChoiceGroup<ObjectMotion["type"]>
          ariaLabel="Workpiece motion"
          value={draft.object_motion.type}
          options={[
            { value: "static", label: "Static" },
            { value: "step_shift", label: "Step shift" },
            { value: "constant_velocity", label: "Const vel" },
            { value: "sinusoidal", label: "Sinusoid" },
          ]}
          onValueChange={(kind) => {
            if (kind === draft.object_motion.type) return;
            const next: ObjectMotion =
              kind === "static"
                ? { type: "static" }
                : kind === "step_shift"
                  ? { type: "step_shift", at_s: 1.5, delta_x_mm: 0, delta_y_mm: 4.5, delta_yaw_deg: 2 }
                  : kind === "constant_velocity"
                    ? { type: "constant_velocity", vx_mm_s: 0, vy_mm_s: 6, omega_deg_s: 1.5 }
                    : { type: "sinusoidal", amp_y_mm: 4, freq_hz: 0.6, start_s: 0.5 };
            update((c) => ({ ...c, object_motion: next }));
          }}
          columns={2}
        />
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
