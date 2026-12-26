import { useState } from "react";
import { NumberField, type SectionProps } from "./shared";
import { Button, Section } from "@vitavision/ui";
import { api } from "../../api/client";
import { errorMessages } from "../../lib/apiError";
import { PLATFORM_FIELDS, motionChoices, sceneKind } from "../../lib/editorScene";
import type { Motion6Dof, ObjectMotion, ScenarioConfig } from "../../types/api";
import { ChoiceGroup } from "../ChoiceGroup";
import { scenarioForTask } from "../../lib/runFamily";
import { useCellStore } from "../../store/useCellStore";
import { useEditorStore } from "../../store/useEditorStore";
import { useGuidanceStore } from "../../store/useGuidanceStore";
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
        <NumberField
          key={key}
          label={label}
          value={motion[key] ?? null}
          step={step}
          onChange={(v) =>
            update((c) =>
              c.object_motion.type === "rigid6_dof"
                ? { ...c, object_motion: { ...c.object_motion, [key]: v } }
                : c,
            )
          }
        />
      ))}
    </div>
  );
}

/** A 3D part whose motion is not a platform motion cannot run: offer the motion of a scenario. */
function RestoreMotion({ draft }: { draft: ScenarioConfig }) {
  const takeSettings = useEditorStore((s) => s.takeSettings);
  const from = scenarioForTask(useGuidanceStore((s) => s.scenarios), draft)?.slug ?? draft.id;
  const [problem, setProblem] = useState<string[] | null>(null);
  const restore = async () => {
    setProblem(null);
    try {
      const { object_motion } = await api.scenarioConfig(from, useCellStore.getState().selected);
      if (object_motion.type !== "rigid6_dof") {
        throw new Error(`The preset ${from} has no platform motion. Set object_motion in the JSON section.`);
      }
      takeSettings((c) => (c.id === draft.id ? { object_motion } : {}));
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
          Use the motion of the scenario {from}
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
            The part rides on a platform that drifts, turns, wobbles and heaves. For a part at rest
            set these to zero, but keep the rest height.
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
          <RestoreMotion draft={draft} />
        )}
        {draft.object_motion.type === "rigid6_dof" && (
          <PlatformMotionFields motion={draft.object_motion} update={update} />
        )}
        {draft.object_motion.type === "step_shift" && (
          <div className="grid grid-cols-3 gap-2">
            <NumberField
              label="At (s)"
              value={draft.object_motion.at_s}
              step={0.1}
              onChange={(v) =>
                update((c) =>
                  c.object_motion.type === "step_shift"
                    ? { ...c, object_motion: { ...c.object_motion, at_s: v } }
                    : c,
                )
              }
            />
            <NumberField
              label="ΔY (mm)"
              value={draft.object_motion.delta_y_mm}
              step={0.5}
              onChange={(v) =>
                update((c) =>
                  c.object_motion.type === "step_shift"
                    ? { ...c, object_motion: { ...c.object_motion, delta_y_mm: v } }
                    : c,
                )
              }
            />
            <NumberField
              label="ΔYaw (°)"
              value={draft.object_motion.delta_yaw_deg}
              step={0.5}
              onChange={(v) =>
                update((c) =>
                  c.object_motion.type === "step_shift"
                    ? { ...c, object_motion: { ...c.object_motion, delta_yaw_deg: v } }
                    : c,
                )
              }
            />
          </div>
        )}
        {draft.object_motion.type === "constant_velocity" && (
          <div className="grid grid-cols-3 gap-2">
            <NumberField
              label="Vx (mm/s)"
              value={draft.object_motion.vx_mm_s}
              step={1}
              onChange={(v) =>
                update((c) =>
                  c.object_motion.type === "constant_velocity"
                    ? { ...c, object_motion: { ...c.object_motion, vx_mm_s: v } }
                    : c,
                )
              }
            />
            <NumberField
              label="Vy (mm/s)"
              value={draft.object_motion.vy_mm_s}
              step={1}
              onChange={(v) =>
                update((c) =>
                  c.object_motion.type === "constant_velocity"
                    ? { ...c, object_motion: { ...c.object_motion, vy_mm_s: v } }
                    : c,
                )
              }
            />
            <NumberField
              label="ω (°/s)"
              value={draft.object_motion.omega_deg_s}
              step={0.5}
              onChange={(v) =>
                update((c) =>
                  c.object_motion.type === "constant_velocity"
                    ? { ...c, object_motion: { ...c.object_motion, omega_deg_s: v } }
                    : c,
                )
              }
            />
          </div>
        )}
        {draft.object_motion.type === "sinusoidal" && (
          <div className="grid grid-cols-3 gap-2">
            <NumberField
              label="Amp Y (mm)"
              value={draft.object_motion.amp_y_mm}
              step={0.5}
              onChange={(v) =>
                update((c) =>
                  c.object_motion.type === "sinusoidal"
                    ? { ...c, object_motion: { ...c.object_motion, amp_y_mm: v } }
                    : c,
                )
              }
            />
            <NumberField
              label="Freq (Hz)"
              value={draft.object_motion.freq_hz}
              step={0.05}
              onChange={(v) =>
                update((c) =>
                  c.object_motion.type === "sinusoidal"
                    ? { ...c, object_motion: { ...c.object_motion, freq_hz: v } }
                    : c,
                )
              }
            />
            <NumberField
              label="Start (s)"
              value={draft.object_motion.start_s}
              step={0.1}
              onChange={(v) =>
                update((c) =>
                  c.object_motion.type === "sinusoidal"
                    ? { ...c, object_motion: { ...c.object_motion, start_s: v } }
                    : c,
                )
              }
            />
          </div>
        )}
      </div>
    </Section>
  );
}
