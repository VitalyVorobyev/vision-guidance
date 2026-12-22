import { type ComponentType, createElement } from "react";
import { renderToStaticMarkup } from "react-dom/server";
import { TooltipProvider } from "@vitavision/ui";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { ApiRequestError } from "../lib/apiError";
import type { RunResponse, ScenarioConfig } from "../types/api";
import e4 from "../types/__fixtures__/runResponse.e4";
import { ControlSection } from "./editor/ControlSection";
import { SceneSection } from "./editor/SceneSection";
import { SensorsSection } from "./editor/SensorsSection";
import type { SectionProps } from "./editor/shared";
import { TaskSection } from "./editor/TaskSection";

const complete = (e4 as unknown as RunResponse).log.config as unknown as ScenarioConfig;

vi.mock("../api/client", () => ({
  api: {
    scenarioConfig: async () => complete,
    // What the server answers to a configuration it cannot read.
    readConfig: async () => {
      throw new ApiRequestError(422, ["missing field `fidelity`"]);
    },
    previewScene: () => new Promise(() => {}),
  },
}));

const { useEditorStore } = await import("../store/useEditorStore");
const { EditorBoundary } = await import("./EditorBoundary");

const SECTIONS: Record<string, ComponentType<SectionProps>> = { TaskSection, SceneSection, SensorsSection, ControlSection };

describe("an incomplete configuration never reaches the form", () => {
  beforeEach(async () => {
    vi.useFakeTimers();
    await useEditorStore.getState().loadPreset(complete.id);
  });
  afterEach(() => vi.useRealTimers());

  const enter: Record<string, () => void> = {
    "typed as JSON": () => useEditorStore.getState().setRawJson(`{ "id": "${complete.id}" }`),
    imported: () => void useEditorStore.getState().openText(`{ "id": "${complete.id}" }`),
  };
  for (const [how, act] of Object.entries(enter)) {
    for (const [name, section] of Object.entries(SECTIONS)) {
      it(`${how}: ${name} renders`, async () => {
        act();
        await vi.advanceTimersByTimeAsync(1000);
        const draft = useEditorStore.getState().draft!;
        const html = renderToStaticMarkup(
          createElement(TooltipProvider, null, createElement(section, { draft, update: () => {} })),
        );
        expect(html).not.toBe("");
      });
    }

    it(`${how}: the text stays, and the server says what is missing`, async () => {
      act();
      await vi.advanceTimersByTimeAsync(1000);
      const s = useEditorStore.getState();
      expect(s.rawJson).toBe(`{ "id": "${complete.id}" }`);
      expect(s.entry).toEqual({ state: "refused", messages: ["missing field `fidelity`"] });
      expect(s.draft).toEqual(complete);
    });
  }
});

describe("EditorBoundary", () => {
  it("shows a defect in place of the Editor instead of failing the page", () => {
    const boundary = new EditorBoundary({ children: "the editor" });
    expect(renderToStaticMarkup(createElement("div", null, boundary.render()))).toContain("the editor");
    boundary.state = EditorBoundary.getDerivedStateFromError(new TypeError("no such field"));
    const html = renderToStaticMarkup(createElement("div", null, boundary.render()));
    expect(html).toContain("no such field");
    expect(html).toContain("Open the JSON section");
    expect(html).not.toContain("the editor");
  });
});
