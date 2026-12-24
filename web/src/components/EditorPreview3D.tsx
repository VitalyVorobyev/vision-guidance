import { useMemo } from "react";
import { Line } from "@react-three/drei";
import {
  AtFrame,
  CameraFrustum,
  FrameAxes,
  FrameTree,
  type PlayheadSource,
  SceneColorsProvider,
} from "@vitavision/three-react";
import {
  CAMERA_FRAME,
  OBJECT_FRAME,
  TCP_FRAME,
  bakePreviewFrames,
  robotDrawing,
} from "../lib/robotScene";
import { cellKey } from "../lib/cells";
import { useMeshHealth, useRobotInfo } from "../store/useCellStore";
import type { PreviewSceneResponse } from "../types/api";
import { RobotMeshes } from "./RobotArm";
import { ObjectAssetMesh } from "./ObjectAssetMesh";
import {
  CELL_CANVAS_PROPS,
  CellEnvironment,
  StereoRigVisual,
  SurfaceWorkpiece,
  WristCameraBody,
  Workpiece,
} from "./cell/CellScene";
import { Scene3D } from "./Scene3D";

const STATIC_PLAYHEAD: PlayheadSource = { get: () => 0 };

/** Live t = 0 3D preview of the edited workcell, robot start pose, and workpiece/surface. */
export function EditorPreview3D({ preview }: { preview: PreviewSceneResponse }) {
  const robotInfo = useRobotInfo(preview.cell.id);
  const meshHealth = useMeshHealth(robotInfo);

  const baked = useMemo(() => bakePreviewFrames(preview), [preview]);
  const drawing = robotDrawing(robotInfo, baked, meshHealth);

  const contourLocal = useMemo<[number, number, number][]>(() => {
    if (preview.workpiece || preview.true_contour_obj_mm.length === 0) return [];
    const pts = preview.true_contour_obj_mm.map(
      (p) => [p[0] / 1000, p[1] / 1000, 0.002] as [number, number, number],
    );
    pts.push(pts[0]!);
    return pts;
  }, [preview]);

  const tc = preview.table_centre_world_m;
  const eye: [number, number, number] = [tc[0] * 0.5 + 0.85, tc[1] * 0.5 - 1.05, tc[2] + 0.85];
  const target: [number, number, number] = [tc[0] * 0.5, tc[1] * 0.5, tc[2] + 0.2];

  return (
    <SceneColorsProvider colors={{}}>
      <Scene3D
        // The opening view is read once, and another cell has its table elsewhere.
        key={cellKey(preview.cell.id)}
        className="h-full w-full"
        up={[0, 0, 1]}
        eye={eye}
        target={target}
        label="Scenario editor 3D preview"
        {...CELL_CANVAS_PROPS}
      >
        <FrameAxes size={0.07} />
        <CellEnvironment cell={preview.cell} externalCamera={preview.external_camera_pose} />
        <FrameTree baked={baked} playhead={STATIC_PLAYHEAD}>
          {drawing.kind === "meshes" && robotInfo && (
            <RobotMeshes key={robotInfo.assets_url} info={robotInfo} guardFrameRate={false} lit={true} />
          )}
          <AtFrame name={OBJECT_FRAME}>
            <FrameAxes size={0.04} />
            {preview.workpiece && <Workpiece workpiece={preview.workpiece} cell={preview.cell} />}
            {preview.surface_mesh && (
              <SurfaceWorkpiece mesh={preview.surface_mesh} cell={preview.cell} />
            )}
            {contourLocal.length >= 2 && <Line points={contourLocal} color="#38bdf8" lineWidth={2.5} />}
            {preview.object_asset && <ObjectAssetMesh asset={preview.object_asset} />}
          </AtFrame>
          <AtFrame name={TCP_FRAME}>
            <FrameAxes size={0.04} />
          </AtFrame>
          <AtFrame name={CAMERA_FRAME}>
            {preview.stereo_rig?.eih_left_in_cam && preview.stereo_rig?.eih_right_in_cam ? (
              <StereoRigVisual
                leftPose={preview.stereo_rig.eih_left_in_cam}
                rightPose={preview.stereo_rig.eih_right_in_cam}
                borderRays={preview.eih_border_rays_z1}
                depth={0.34}
                active={true}
              />
            ) : (
              <>
                <WristCameraBody />
                <FrameAxes size={0.03} />
                {preview.eih_border_rays_z1.length >= 12 && (
                  <CameraFrustum borderRays={preview.eih_border_rays_z1} depth={0.34} active={true} />
                )}
              </>
            )}
          </AtFrame>
        </FrameTree>
        {preview.stereo_rig?.ext_left_world && preview.stereo_rig?.ext_right_world && (
          <StereoRigVisual
            leftPose={preview.stereo_rig.ext_left_world}
            rightPose={preview.stereo_rig.ext_right_world}
            borderRays={preview.ext_border_rays_z1}
            depth={0.68}
            scale={1.35}
          />
        )}
      </Scene3D>
    </SceneColorsProvider>
  );
}
