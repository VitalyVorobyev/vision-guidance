import { Section } from "@vitavision/ui";
import type { StereoCalibrationMismatch, StereoRigMode } from "../../types/api";
import { ChoiceGroup } from "../ChoiceGroup";
import { NumberField, defaultStereoMismatch, type SectionProps } from "./shared";

const STEREO_RIG_CHOICES: { value: StereoRigMode; label: string }[] = [
  { value: "mono", label: "Mono" },
  { value: "wrist_stereo", label: "Wrist L|R" },
  { value: "ceiling_stereo", label: "Ceiling L|R" },
  { value: "dual_stereo", label: "Dual" },
];

const STEREO_MISMATCH_FIELDS: { key: keyof StereoCalibrationMismatch; label: string }[] = [
  { key: "eih_baseline_mm", label: "Wrist baseline err (mm)" },
  { key: "eih_pitch_deg", label: "Wrist pitch drift (°)" },
  { key: "eih_vergence_deg", label: "Wrist vergence err (°)" },
  { key: "ext_pitch_deg", label: "Ceiling pitch drift (°)" },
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
            {STEREO_MISMATCH_FIELDS.map(({ key, label }) => (
              <NumberField
                key={key}
                label={label}
                value={stMismatch[key]}
                step={0.1}
                onChange={(v) =>
                  update((c) => ({
                    ...c,
                    stereo_mismatch: { ...defaultStereoMismatch(c), [key]: v },
                  }))
                }
              />
            ))}
          </div>
        )}
      </div>
    </Section>
  );
}
