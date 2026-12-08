import type { SectionProps } from "./shared";
import { ObjectWorkpieceSection } from "./ObjectWorkpieceSection";
import { PlanarWorkpieceSection } from "./PlanarWorkpieceSection";
import { Surface3DSection } from "./Surface3DSection";
import { WorkpieceMotionSection } from "./WorkpieceMotionSection";

export function SceneSection({ draft, update }: SectionProps) {
  return (
    <div className="flex flex-col gap-4">
      {draft.object_follow && <ObjectWorkpieceSection draft={draft} update={update} />}

      {draft.surface_3d ? (
        <Surface3DSection draft={draft} update={update} />
      ) : (
        <PlanarWorkpieceSection draft={draft} update={update} />
      )}

      <WorkpieceMotionSection draft={draft} update={update} />
    </div>
  );
}
