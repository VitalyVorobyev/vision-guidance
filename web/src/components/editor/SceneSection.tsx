import { Section } from "@vitavision/ui";
import { sceneKind } from "../../lib/editorScene";
import type { SectionProps } from "./shared";
import { ObjectWorkpieceSection } from "./ObjectWorkpieceSection";
import { PartPlaneFields, PartPoseFields } from "./PartPlacement";
import { PlanarWorkpieceSection } from "./PlanarWorkpieceSection";
import { Surface3DSection } from "./Surface3DSection";
import { WorkpieceMotionSection } from "./WorkpieceMotionSection";

/** The scene settings the scenario's task reads; the others would change nothing. */
export function SceneSection({ draft, update }: SectionProps) {
  const kind = sceneKind(draft);
  return (
    <div className="flex flex-col gap-4">
      {kind === "object" ? (
        <>
          <ObjectWorkpieceSection draft={draft} update={update} />
          <Section title="Start Pose">
            <PartPoseFields draft={draft} update={update} />
          </Section>
        </>
      ) : kind === "surface" ? (
        <Surface3DSection draft={draft} update={update} />
      ) : kind === "pose_reach" ? (
        <Section title="Workpiece Plane">
          <div className="flex flex-col gap-2">
            <p className="text-[11px] leading-snug text-fg-muted">
              The bracket's shape is part of the task, and the seed draws where it lies.
            </p>
            <PartPlaneFields draft={draft} update={update} />
          </div>
        </Section>
      ) : (
        <PlanarWorkpieceSection draft={draft} update={update} />
      )}

      <WorkpieceMotionSection draft={draft} update={update} />
    </div>
  );
}
