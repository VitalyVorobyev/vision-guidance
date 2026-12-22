// @vitest-environment happy-dom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { expect, it, vi } from "vitest";

vi.mock("./components/ScenarioEditor", () => ({
  ScenarioEditor: () => {
    throw new TypeError("a defect in the Editor");
  },
}));
vi.mock("./components/Toolbar", () => ({ Toolbar: () => "the toolbar" }));
// WebGL and the server are not there; none of these is on screen in the Editor's tab.
for (const path of ["Viewport3D", "CameraStage2D", "VisionLabPanel", "PresentView", "Inspector"]) {
  vi.doMock(`./components/${path}`, () => ({ [path]: () => null }));
}
vi.mock("./api/client", () => ({ api: new Proxy({}, { get: () => () => new Promise(() => {}) }) }));

it("keeps the rest of the Studio up when the Editor cannot render", async () => {
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  vi.spyOn(console, "error").mockImplementation(() => {});
  const { useGuidanceStore } = await import("./store/useGuidanceStore");
  const { default: App } = await import("./App");
  useGuidanceStore.setState({ workspaceTab: "editor" });
  const page = document.body.appendChild(document.createElement("div"));
  const root = createRoot(page);
  await act(async () => root.render(<App />));
  expect(page.textContent).toContain("the toolbar");
  expect(page.textContent).toContain("a defect in the Editor");
  expect(page.textContent).toContain("Open the JSON section");
  await act(async () => root.unmount());
});
