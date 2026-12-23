import type { RunSummary, StereoPitchVerdict } from "../types/api";

export const PITCH_CHECK_TEXT: Record<StereoPitchVerdict, string> = {
  not_checked: "not checked",
  in_order: "in order",
  fault: "fault",
};

/**
 * Pitch check of a run for the report. A run that was not checked all the way says how much of it
 * was, or how many image pairs were above the limit, so that it does not read as a healthy rig.
 */
export function pitchCheckText(sum: RunSummary): string {
  if (!sum.stereo_pitch_check) return "";
  const text = PITCH_CHECK_TEXT[sum.stereo_pitch_check];
  if (sum.stereo_pitch_check !== "not_checked") return text;
  if (sum.stereo_pitch_pairs_above) {
    return `${text}: image pairs above the limit ${sum.stereo_pitch_pairs_above}, never enough in a row for a fault`;
  }
  const share = 100 * (sum.stereo_pitch_checked_frac ?? 0);
  if (share === 0) return text;
  const gap = (sum.stereo_pitch_unchecked_s ?? 0).toFixed(2);
  return `${text} throughout: ${share.toFixed(0)} % of the image pairs, up to ${gap} s without`;
}
