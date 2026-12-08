import { Field, NumberInput, Section } from "@vitavision/ui";
import type { StereoCalibrationMismatch, StereoRigMode } from "../../types/api";
import { ChoiceGroup } from "../ChoiceGroup";
import { defaultStereoMismatch, type SectionProps } from "./shared";

const STEREO_RIG_CHOICES: { value: StereoRigMode; label: string }[] = [
  { value: "mono", label: "Mono" },
  { value: "wrist_stereo", label: "Wrist L|R" },
  { value: "ceiling_stereo", label: "Ceiling L|R" },
  { value: "dual_stereo", label: "Dual" },
];

const STEREO_MISMATCH_FIELDS: { key: keyof StereoCalibrationMismatch; label: string; limit: number }[] = [
  { key: "eih_baseline_mm", label: "Wrist baseline err (mm)", limit: 10 },
  { key: "eih_pitch_deg", label: "Wrist pitch drift (°)", limit: 5 },
  { key: "eih_vergence_deg", label: "Wrist vergence err (°)", limit: 5 },
  { key: "ext_pitch_deg", label: "Ceiling pitch drift (°)", limit: 5 },
];

export function StereoRigSection({ draft, update }: SectionProps) {
  const stereoMode: StereoRigMode = draft.stereo_rig ?? "mono";
  const stMismatch = defaultStereoMismatch(draft);

  return (
    <Section title="Calibrated Stereo Rig">
      <div className="flex flex-col gap-3">
        <ChoiceGroup<StereoRigMode>
          ariaLabel="Stereo rig architecture"
          value={stereoMode}
          options={STEREO_RIG_CHOICES}
          onValueChange={(v) => update((c) => ({ ...c, stereo_rig: v }))}
          columns={4}
        />
        {stereoMode !== "mono" && (
          <div className="grid grid-cols-2 gap-2">
            {STEREO_MISMATCH_FIELDS.map(({ key, label, limit }) => (
              <Field key={key} label={label}>
                <NumberInput
                  value={stMismatch[key]}
                  min={-limit}
                  max={limit}
                  step={0.1}
                  onValueChange={(v) =>
                    update((c) => ({
                      ...c,
                      stereo_mismatch: { ...defaultStereoMismatch(c), [key]: v },
                    }))
                  }
                />
              </Field>
            ))}
          </div>
        )}
      </div>
    </Section>
  );
}
