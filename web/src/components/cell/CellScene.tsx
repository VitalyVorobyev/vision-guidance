/**
 * The workcell as the tier B renderer sees it (ADR 0012): the overhead panel light, the
 * textured worktable on its frame, the robot pedestal, the floor, and the workpiece as a
 * solid plate. Everything is placed from the server's `cell` description, so the 3D view
 * and the synthetic camera images show one cell.
 */

import { useEffect, useMemo, useState } from "react";
import { useThree } from "@react-three/fiber";
import { Line } from "@react-three/drei";
import * as THREE from "three";
import { RectAreaLightUniformsLib } from "three/examples/jsm/lights/RectAreaLightUniformsLib.js";
import { CameraFrustum, SceneColorsProvider } from "@vitavision/three-react";
import type { CellWire, Isometry3Json, SurfaceMeshWire, WorkpieceWire } from "../../types/api";
import { albedoColour, outlineToShape, tableLegHeight } from "../../lib/cellScene";

/** Props every cell view passes to `SceneCanvas`. */
export const CELL_CANVAS_PROPS = {
  lighting: "none",
  shadows: "soft",
  environment: "room",
  environmentIntensity: 0.1,
  background: "#7d8287",
  toneMapping: "neutral",
  exposure: 1.0,
  grid: 0,
} as const;

let rectAreaReady = false;

/*
 * Light budget, matched to the renderer's normalisation (ADR 0012): three's Lambert term is
 * albedo / π × irradiance, so a total of about π lx at the table centre shows each surface at
 * its albedo (table ≈ 0.13, part ≈ 0.6), like `bg_dn` / `fg_dn` in the image. Measured in the
 * Studio (table pixel, external view): spot ≈ 2 lx, area light ≈ 1 lx, room fill ≈ 0.6 lx.
 */
const SPOT_CANDELA = 2.4;
const PANEL_LUMINANCE = 2;
const AMBIENT_IRRADIANCE = 0.3;

/** A grayscale relative-albedo texture from the server, sampled linearly (no sRGB decode). */
function useAlbedoTexture(url: string | undefined, repeat?: number): THREE.Texture | null {
  const [tex, setTex] = useState<THREE.Texture | null>(null);
  const invalidate = useThree((s) => s.invalidate);
  useEffect(() => {
    if (!url) return;
    let cancelled = false;
    let loaded: THREE.Texture | null = null;
    new THREE.TextureLoader().load(
      url,
      (t) => {
        if (cancelled) {
          t.dispose();
          return;
        }
        t.colorSpace = THREE.NoColorSpace;
        t.anisotropy = 8;
        if (repeat) {
          t.wrapS = THREE.RepeatWrapping;
          t.wrapT = THREE.RepeatWrapping;
          t.repeat.set(repeat, repeat);
          t.offset.set(0.5, 0.5);
        }
        loaded = t;
        setTex(t);
        invalidate();
      },
      undefined,
      () => undefined,
    );
    return () => {
      cancelled = true;
      loaded?.dispose();
    };
  }, [url, repeat, invalidate]);
  return tex;
}

/** Seeded concrete-like noise for the floor (client-side; no camera ever sees the floor). */
function useConcreteTexture(): THREE.Texture | null {
  const texture = useMemo(() => {
    if (typeof document === "undefined") return null;
    const n = 256;
    const canvas = document.createElement("canvas");
    canvas.width = n;
    canvas.height = n;
    const ctx = canvas.getContext("2d");
    if (!ctx) return null;
    const img = ctx.createImageData(n, n);
    let seed = 0x5eed;
    const rand = () => {
      seed = (seed * 1664525 + 1013904223) >>> 0;
      return seed / 4294967296;
    };
    const coarse = Array.from({ length: 17 * 17 }, rand);
    for (let y = 0; y < n; y++) {
      for (let x = 0; x < n; x++) {
        const gx = (x / n) * 16;
        const gy = (y / n) * 16;
        const ix = Math.floor(gx);
        const iy = Math.floor(gy);
        const tx = gx - ix;
        const ty = gy - iy;
        const c = (i: number, j: number) => coarse[(j % 17) * 17 + (i % 17)]!;
        const blot =
          c(ix, iy) * (1 - tx) * (1 - ty) + c(ix + 1, iy) * tx * (1 - ty) + c(ix, iy + 1) * (1 - tx) * ty + c(ix + 1, iy + 1) * tx * ty;
        const v = 150 + 30 * (blot - 0.5) + 22 * (rand() - 0.5);
        const o = (y * n + x) * 4;
        img.data[o] = v;
        img.data[o + 1] = v;
        img.data[o + 2] = v;
        img.data[o + 3] = 255;
      }
    }
    ctx.putImageData(img, 0, 0);
    const t = new THREE.CanvasTexture(canvas);
    t.wrapS = THREE.RepeatWrapping;
    t.wrapT = THREE.RepeatWrapping;
    t.repeat.set(26, 26); // ≈ 2.3 m per tile on the 60 m floor (fog hides its edge)
    t.colorSpace = THREE.SRGBColorSpace;
    return t;
  }, []);
  useEffect(() => () => texture?.dispose(), [texture]);
  return texture;
}

function PoseGroup({ pose, children }: { pose: Isometry3Json; children: React.ReactNode }) {
  return (
    <group position={pose.translation} quaternion={pose.rotation}>
      {children}
    </group>
  );
}

/** The ceiling panel: emissive diffuser in a housing, a rectangular area light for its shape
 *  on metal, and a soft shadow-casting spot from its centre. */
function PanelLight({ cell }: { cell: CellWire }) {
  const [w, h] = cell.light.size_m;
  const light = cell.light.world_se3_light;
  const top = cell.table.world_se3_top.translation;
  if (!rectAreaReady) {
    RectAreaLightUniformsLib.init();
    rectAreaReady = true;
  }
  const spot = useMemo(() => {
    const s = new THREE.SpotLight("#fff6ea", SPOT_CANDELA, 0, 0.62, 1.0, 2);
    s.position.set(...light.translation);
    s.target.position.set(top[0], top[1], top[2]);
    s.castShadow = true;
    s.shadow.mapSize.set(2048, 2048);
    s.shadow.camera.near = 0.3;
    s.shadow.camera.far = 3.0;
    s.shadow.radius = 6;
    s.shadow.blurSamples = 16;
    s.shadow.bias = -0.0004;
    return s;
  }, [light, top]);
  useEffect(() => () => spot.dispose(), [spot]);
  const ceiling = light.translation[2] + 0.6;
  return (
    <>
      <PoseGroup pose={light}>
        {/* RectAreaLight shines along its local -Z, like the panel. */}
        <rectAreaLight args={["#fff6ea", PANEL_LUMINANCE, w, h]} />
        <mesh position={[0, 0, 0.002]}>
          <planeGeometry args={[w, h]} />
          <meshStandardMaterial color="#ffffff" emissive="#fff6ea" emissiveIntensity={2.2} side={THREE.DoubleSide} />
        </mesh>
        <mesh position={[0, 0, 0.03]}>
          <boxGeometry args={[w + 0.04, h + 0.04, 0.05]} />
          <meshStandardMaterial color="#c9ccd0" metalness={0.6} roughness={0.4} />
        </mesh>
        {/* Suspension cables up to the ceiling */}
        {[-1, 1].flatMap((sx) =>
          [-1, 1].map((sy) => (
            <mesh
              key={`${sx}${sy}`}
              position={[(sx * w) / 2.4, (sy * h) / 2.4, (ceiling - light.translation[2]) / 2]}
              rotation={[Math.PI / 2, 0, 0]}
            >
              <cylinderGeometry args={[0.0015, 0.0015, ceiling - light.translation[2], 6]} />
              <meshStandardMaterial color="#2b2f33" metalness={0.8} roughness={0.4} />
            </mesh>
          )),
        )}
      </PoseGroup>
      <primitive object={spot} />
      <primitive object={spot.target} />
      <hemisphereLight args={["#e8edf2", "#5a5d60", AMBIENT_IRRADIANCE]} />
    </>
  );
}

/** Worktable: textured top slab on an aluminium-profile frame standing on the floor. */
function WorkTable({ cell }: { cell: CellWire }) {
  const tex = useAlbedoTexture(cell.table.texture_url);
  const [sx, sy] = cell.table.size_m;
  const slab = 0.025;
  const legH = tableLegHeight(cell) - slab;
  const colour = useMemo(() => albedoColour(cell.table.albedo, tex !== null), [cell.table.albedo, tex]);
  const profile = "#b8bcc1";
  const inset = 0.03;
  return (
    <PoseGroup pose={cell.table.world_se3_top}>
      <mesh position={[0, 0, -slab / 2]} receiveShadow castShadow>
        <boxGeometry args={[sx, sy, slab]} />
        <meshStandardMaterial attach="material-0" color="#26282b" roughness={0.8} />
        <meshStandardMaterial attach="material-1" color="#26282b" roughness={0.8} />
        <meshStandardMaterial attach="material-2" color="#26282b" roughness={0.8} />
        <meshStandardMaterial attach="material-3" color="#26282b" roughness={0.8} />
        <meshStandardMaterial attach="material-4" color={colour} map={tex} roughness={0.72} metalness={0.0} />
        <meshStandardMaterial attach="material-5" color="#26282b" roughness={0.8} />
      </mesh>
      {legH > 0.05 &&
        [-1, 1].flatMap((ix) =>
          [-1, 1].map((iy) => (
            <mesh
              key={`${ix}${iy}`}
              position={[ix * (sx / 2 - inset), iy * (sy / 2 - inset), -slab - legH / 2]}
              castShadow
              receiveShadow
            >
              <boxGeometry args={[0.04, 0.04, legH]} />
              <meshStandardMaterial color={profile} metalness={0.7} roughness={0.35} />
            </mesh>
          )),
        )}
      {legH > 0.05 &&
        [0, 1].map((axis) =>
          [-1, 1].map((side) => (
            <mesh
              key={`apron${axis}${side}`}
              position={axis === 0 ? [0, side * (sy / 2 - inset), -slab - 0.03] : [side * (sx / 2 - inset), 0, -slab - 0.03]}
              castShadow
            >
              <boxGeometry args={axis === 0 ? [sx - 2 * inset, 0.04, 0.04] : [0.04, sy - 2 * inset, 0.04]} />
              <meshStandardMaterial color={profile} metalness={0.7} roughness={0.35} />
            </mesh>
          )),
        )}
    </PoseGroup>
  );
}

/** Floor, robot pedestal and the external camera's mount: the cell around the table. */
export function CellEnvironment({
  cell,
  externalCamera,
}: {
  cell: CellWire;
  externalCamera?: Isometry3Json | undefined;
}) {
  const concrete = useConcreteTexture();
  const [px, py] = cell.pedestal.size_m;
  const pedH = -cell.floor_z_m;
  const ceiling = cell.light.world_se3_light.translation[2] + 0.6;
  const scene = useThree((s) => s.scene);
  useEffect(() => {
    scene.fog = new THREE.Fog("#7d8287", 4.5, 11);
    return () => {
      scene.fog = null;
    };
  }, [scene]);
  return (
    <>
      <PanelLight cell={cell} />
      <mesh position={[0, 0, cell.floor_z_m]} receiveShadow>
        <planeGeometry args={[60, 60]} />
        <meshStandardMaterial color="#ffffff" map={concrete} roughness={0.92} />
      </mesh>
      {/* Robot pedestal: its top is the robot base plane (world z = 0). */}
      <mesh position={[0, 0, -pedH / 2]} castShadow receiveShadow>
        <boxGeometry args={[px, py, pedH]} />
        <meshStandardMaterial color="#3a3f45" metalness={0.35} roughness={0.55} />
      </mesh>
      <mesh position={[0, 0, -0.006]} receiveShadow>
        <boxGeometry args={[px + 0.03, py + 0.03, 0.012]} />
        <meshStandardMaterial color="#5f656b" metalness={0.6} roughness={0.4} />
      </mesh>
      <WorkTable cell={cell} />
      {externalCamera && (
        <PoseGroup pose={externalCamera}>
          {/* Camera body behind the lens (camera +Z is the optical axis). */}
          <mesh position={[0, 0, -0.035]}>
            <boxGeometry args={[0.045, 0.045, 0.06]} />
            <meshStandardMaterial color="#1f2328" metalness={0.4} roughness={0.5} />
          </mesh>
          <mesh position={[0, 0, 0.004]} rotation={[Math.PI / 2, 0, 0]}>
            <cylinderGeometry args={[0.014, 0.016, 0.02, 20]} />
            <meshStandardMaterial color="#0d0f11" metalness={0.5} roughness={0.3} />
          </mesh>
          {/* Drop rod to the ceiling (world +Z is camera -Z for a downward camera). */}
          <mesh position={[0, 0, -0.065 - (ceiling - externalCamera.translation[2]) / 2]} rotation={[Math.PI / 2, 0, 0]}>
            <cylinderGeometry args={[0.008, 0.008, ceiling - externalCamera.translation[2], 10]} />
            <meshStandardMaterial color="#8c9196" metalness={0.8} roughness={0.35} />
          </mesh>
        </PoseGroup>
      )}
    </>
  );
}

/** Small camera body on the robot's wrist camera frame. */
export function WristCameraBody() {
  return (
    <group>
      <mesh position={[0, 0, -0.022]}>
        <boxGeometry args={[0.034, 0.034, 0.036]} />
        <meshStandardMaterial color="#1f2328" metalness={0.4} roughness={0.5} />
      </mesh>
      <mesh position={[0, 0, 0.002]} rotation={[Math.PI / 2, 0, 0]}>
        <cylinderGeometry args={[0.01, 0.011, 0.014, 18]} />
        <meshStandardMaterial color="#0d0f11" metalness={0.5} roughness={0.3} />
      </mesh>
    </group>
  );
}

/** Calibrated stereo rig: two housings connected by a baseline crossbar and optional L/R frusta. */
export function StereoRigVisual({
  leftPose,
  rightPose,
  borderRays,
  depth,
  showFrusta = true,
  active = false,
  onSelect,
  scale = 1,
}: {
  leftPose: Isometry3Json;
  rightPose: Isometry3Json;
  borderRays?: number[] | undefined;
  depth: number;
  showFrusta?: boolean;
  active?: boolean;
  onSelect?: (() => void) | undefined;
  scale?: number;
}) {
  const barTransform = useMemo(() => {
    const a = new THREE.Vector3(...leftPose.translation);
    const b = new THREE.Vector3(...rightPose.translation);
    const diff = b.clone().sub(a);
    const length = diff.length();
    const mid = a.clone().add(b).multiplyScalar(0.5);
    const quat = new THREE.Quaternion();
    if (length > 1e-5) {
      quat.setFromUnitVectors(new THREE.Vector3(0, 1, 0), diff.clone().divideScalar(length));
    }
    return { mid: [mid.x, mid.y, mid.z] as [number, number, number], quat, length };
  }, [leftPose, rightPose]);

  return (
    <group>
      {/* Baseline crossbar */}
      {barTransform.length > 1e-4 && (
        <mesh position={barTransform.mid} quaternion={barTransform.quat}>
          <cylinderGeometry args={[0.004 * scale, 0.004 * scale, barTransform.length, 10]} />
          <meshStandardMaterial color="#94a3b8" metalness={0.65} roughness={0.35} />
        </mesh>
      )}
      {[
        { key: "left", pose: leftPose, ringColor: "#38bdf8" },
        { key: "right", pose: rightPose, ringColor: "#a855f7" },
      ].map(({ key, pose, ringColor }) => (
        <PoseGroup key={key} pose={pose}>
          <mesh position={[0, 0, -0.018 * scale]}>
            <boxGeometry args={[0.024 * scale, 0.024 * scale, 0.028 * scale]} />
            <meshStandardMaterial color="#1f2328" metalness={0.45} roughness={0.48} />
          </mesh>
          <mesh position={[0, 0, 0.002 * scale]} rotation={[Math.PI / 2, 0, 0]}>
            <cylinderGeometry args={[0.008 * scale, 0.009 * scale, 0.012 * scale, 16]} />
            <meshStandardMaterial color={ringColor} metalness={0.35} roughness={0.4} />
          </mesh>
          {showFrusta && borderRays && borderRays.length >= 12 && (
            <SceneColorsProvider colors={{ signal: ringColor }}>
              <CameraFrustum
                borderRays={borderRays}
                depth={depth}
                active={active}
                onSelect={onSelect}
              />
            </SceneColorsProvider>
          )}
        </PoseGroup>
      ))}
    </group>
  );
}

/**
 * The workpiece and its distractors as solid brushed-metal plates, top face at object z = 0.
 * Place inside the workpiece's object frame.
 */
export function Workpiece({ workpiece, cell }: { workpiece: WorkpieceWire; cell: CellWire }) {
  const t = cell.part.thickness_m;
  const tex = useAlbedoTexture(cell.part.texture_url, 1 / cell.part.texture_size_m);
  const geometries = useMemo(() => {
    const outlines = [workpiece.primary, ...workpiece.distractors];
    return outlines.flatMap((o) => {
      const shape = outlineToShape(o);
      if (!shape) return [];
      const g = new THREE.ExtrudeGeometry(shape, { depth: t, bevelEnabled: false, curveSegments: 1 });
      g.translate(0, 0, -t);
      return [g];
    });
  }, [workpiece, t]);
  useEffect(() => () => geometries.forEach((g) => g.dispose()), [geometries]);
  const [ax, ay] = cell.part.roughness;
  const material = useMemo(() => {
    const m = new THREE.MeshPhysicalMaterial({
      color: albedoColour(cell.part.albedo, tex !== null),
      // Like the tier B renderer: a diffuse albedo with a GGX highlight on top. A true metal
      // (metalness 1) would drop the diffuse term and look dark next to the bright image.
      metalness: 0.15,
      roughness: Math.sqrt((ax + ay) / 2),
      anisotropy: Math.min(1, Math.max(0, 1 - ax / ay)),
      anisotropyRotation: 0,
      map: tex,
      envMapIntensity: 0.8,
    });
    return m;
  }, [cell.part.albedo, tex, ax, ay]);
  useEffect(() => () => material.dispose(), [material]);
  return (
    <>
      {geometries.map((g, i) => (
        <mesh key={i} geometry={g} material={material} castShadow receiveShadow />
      ))}
    </>
  );
}

/**
 * 3D machined panel with engraved V-groove seam and nominal seam curve for E5 laser runs.
 * Placed inside the workpiece's `OBJECT_FRAME` (surface-origin-local metres).
 */
export function SurfaceWorkpiece({ mesh, cell }: { mesh: SurfaceMeshWire; cell: CellWire }) {
  const geometry = useMemo(() => {
    const geom = new THREE.BufferGeometry();
    const pos = new Float32Array(mesh.positions.length * 3);
    const norm = new Float32Array(mesh.normals.length * 3);
    for (let i = 0; i < mesh.positions.length; i++) {
      const p = mesh.positions[i]!;
      pos[i * 3] = p[0];
      pos[i * 3 + 1] = p[1];
      pos[i * 3 + 2] = p[2];
    }
    for (let i = 0; i < mesh.normals.length; i++) {
      const n = mesh.normals[i]!;
      norm[i * 3] = n[0];
      norm[i * 3 + 1] = n[1];
      norm[i * 3 + 2] = n[2];
    }
    geom.setAttribute("position", new THREE.BufferAttribute(pos, 3));
    geom.setAttribute("normal", new THREE.BufferAttribute(norm, 3));
    geom.setIndex(mesh.indices);
    return geom;
  }, [mesh]);
  useEffect(() => () => geometry.dispose(), [geometry]);

  const [ax, ay] = cell.part.roughness;
  const material = useMemo(
    () =>
      new THREE.MeshPhysicalMaterial({
        color: albedoColour(cell.part.albedo, false),
        metalness: 0.2,
        roughness: Math.sqrt((ax + ay) / 2),
        side: THREE.DoubleSide,
        envMapIntensity: 0.85,
      }),
    [cell.part.albedo, ax, ay],
  );
  useEffect(() => () => material.dispose(), [material]);

  return (
    <group>
      <mesh geometry={geometry} material={material} castShadow receiveShadow />
      {mesh.seam_curve.length >= 2 && (
        <Line points={mesh.seam_curve} color="#38bdf8" lineWidth={2.2} />
      )}
    </group>
  );
}
