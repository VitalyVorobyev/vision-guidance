/**
 * Robot link meshes, downloaded and parsed once per URL with the `@vitavision/three` glTF
 * loader. Every run builds a new frame tree and `Robot` loads its meshes again for it: from
 * this cache that is a clone (shared geometry), not a download.
 */

import { type MeshLoader, gltfMeshLoader } from "@vitavision/three";
import type { Object3D } from "three";

const cache = new Map<string, Promise<Object3D>>();
let gltf: MeshLoader | undefined;

/** A glTF loader that fetches each URL once and hands out clones. */
export const cachedMeshLoader: MeshLoader = {
  load(url: string): Promise<Object3D> {
    let mesh = cache.get(url);
    if (!mesh) {
      gltf ??= gltfMeshLoader();
      // A failure is kept too, so a missing mesh is not asked for again on every run.
      // Reloading the page retries.
      mesh = gltf.load(url);
      cache.set(url, mesh);
    }
    return mesh.then((m) => m.clone(true));
  },
};
