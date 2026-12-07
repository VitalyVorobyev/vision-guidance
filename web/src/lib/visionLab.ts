import type {
  AcquisitionStatus,
  L1MethodInspection,
  L1SceneCatalogEntry,
  L4CatalogScene,
  L4MethodInspection,
  StudySplit,
} from "../types/api";

export type SplitFilter = StudySplit | "all";

/** Filter L1 scenes by split (`dev`, `heldout`, `all`) and scene family (`all` or family slug). */
export function filterL1Scenes(
  scenes: L1SceneCatalogEntry[],
  split: SplitFilter,
  family: string,
): L1SceneCatalogEntry[] {
  return scenes.filter((s) => {
    if (split !== "all" && s.split !== split) return false;
    if (family !== "all" && s.family !== family) return false;
    return true;
  });
}

/** Collect unique family slugs in display order, prefixed with `"all"`. */
export function collectSceneFamilies(scenes: L1SceneCatalogEntry[]): string[] {
  const seen = new Set<string>();
  const out = ["all"];
  for (const s of scenes) {
    if (!seen.has(s.family)) {
      seen.add(s.family);
      out.push(s.family);
    }
  }
  return out;
}

/** Convert `[u, v]` pixel vertices into a closed SVG `<polygon>` / `<polyline>` `points` attribute. */
export function toSvgPointsAttr(points: readonly [number, number][]): string {
  return points.map(([u, v]) => `${u.toFixed(2)},${v.toFixed(2)}`).join(" ");
}

/** Map acquisition status onto `@vitavision/ui` `Badge` tones. */
export function statusBadgeTone(
  status: AcquisitionStatus,
): "normal" | "warning" | "defect" | "info" {
  switch (status) {
    case "success":
      return "normal";
    case "wrong_object":
      return "warning";
    case "gross_error":
    case "no_object":
      return "defect";
  }
}

/** Human-readable label for acquisition outcome status. */
export function formatAcquisitionStatus(status: AcquisitionStatus): string {
  switch (status) {
    case "success":
      return "ok";
    case "wrong_object":
      return "wrong";
    case "no_object":
      return "none";
    case "gross_error":
      return "gross";
  }
}

/** Short display label for a model revision string (`repo@40hex` -> `repo@7hex`). */
export function shortModelVersion(version: string): string {
  return version.replace(/@([0-9a-f]{7})[0-9a-f]{33}/gi, "@$1");
}

/** Sort learned methods first when comparing, preserving relative stability on ties. */
export function pickDefaultMethod(methods: L1MethodInspection[]): string {
  const preferred = ["sam2_click", "sam3_click", "sam3_text", "classical_outline_match"];
  for (const name of preferred) {
    if (methods.some((m) => m.method === name)) return name;
  }
  return methods[0]?.method ?? "";
}

/** Filter L4 variant scenes by split (`dev`, `heldout`, `all`) and variant family. */
export function filterL4Scenes(
  scenes: L4CatalogScene[],
  split: SplitFilter,
  family: string,
): L4CatalogScene[] {
  return scenes.filter((s) => {
    if (split !== "all" && s.split !== split) return false;
    if (family !== "all" && s.family !== family) return false;
    return true;
  });
}

/** Default L4 method selection prioritizing intermediate-layer features (`LIT-002`). */
export function pickDefaultL4Method(methods: L4MethodInspection[]): string {
  const preferred = [
    "dinov3_vits16_interm",
    "pe_core_s16_interm",
    "dinov3_vits16_final",
    "pe_core_s16_final",
    "classical_similarity",
  ];
  for (const name of preferred) {
    if (methods.some((m) => m.method === name)) return name;
  }
  return methods[0]?.method ?? "";
}

/** Color code per-keypoint snapped error against the 3.5 mm wrong-feature threshold. */
export function keypointErrorStroke(errMm: number | undefined): string {
  if (errMm === undefined || Number.isNaN(errMm)) return "#f43f5e";
  if (errMm <= 2.0) return "#10b981";
  if (errMm <= 3.5) return "#f59e0b";
  return "#f43f5e";
}
