// @vitest-environment happy-dom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { expect, it, vi } from "vitest";
import { Scene3D } from "./Scene3D";

(globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;

it("without WebGL says why there is no 3D view, and the page around it stays", async () => {
  const page = document.body.appendChild(document.createElement("div"));
  const root = createRoot(page);
  await act(async () =>
    root.render(
      <div>
        <p>camera image</p>
        <Scene3D>
          <group />
        </Scene3D>
      </div>,
    ),
  );
  expect(page.textContent).toContain("camera image");
  expect(page.textContent).toContain("cannot draw with WebGL");
  await act(async () => root.unmount());
});

it("does not blame WebGL for an error of the scene", async () => {
  vi.resetModules();
  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockReturnValue({ getExtension: () => null } as never);
  vi.spyOn(console, "error").mockImplementation(() => {});
  vi.doMock("@vitavision/three-react", () => ({
    SceneCanvas: () => {
      throw new TypeError("no such link");
    },
  }));
  const { Scene3D: Fresh } = await import("./Scene3D");
  const page = document.body.appendChild(document.createElement("div"));
  const root = createRoot(page);
  await act(async () => root.render(<Fresh>{null}</Fresh>));
  expect(page.textContent).toContain("defect in the Studio (no such link)");
  expect(page.textContent).not.toContain("WebGL");
  await act(async () => root.unmount());
  vi.restoreAllMocks();
});
