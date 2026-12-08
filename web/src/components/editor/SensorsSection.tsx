import type { SectionProps } from "./shared";
import { MismatchSection } from "./MismatchSection";
import { RenderSection } from "./RenderSection";
import { StereoRigSection } from "./StereoRigSection";
import { TimingSection } from "./TimingSection";

export function SensorsSection({ draft, update }: SectionProps) {
  return (
    <div className="flex flex-col gap-4">
      <StereoRigSection draft={draft} update={update} />
      <TimingSection draft={draft} update={update} />
      <RenderSection draft={draft} update={update} />
      <MismatchSection draft={draft} update={update} />
    </div>
  );
}
