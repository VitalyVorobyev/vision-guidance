// @vitest-environment happy-dom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { TooltipProvider } from "@vitavision/ui";
import { expect, it, vi } from "vitest";
import { ChartCard } from "./ChartCard";

/** The first step of a live run often has no observation: one point, without a value. */
it("draws nothing for a single point without a value", async () => {
  vi.stubGlobal("IS_REACT_ACT_ENVIRONMENT", true);
  const page = document.body.appendChild(document.createElement("div"));
  const root = createRoot(page);
  const draw = (y: number) =>
    act(async () =>
      root.render(
        <TooltipProvider>
          <ChartCard
            title="Observation age"
            unit="ms"
            caption=""
            series={[{ name: "On arrival", points: [{ x: 0, y }] }]}
            refs={[]}
            readout={[]}
            hovering={false}
            xEnd={1}
            overlays={{ bands: [], markers: [] }}
            cursor={0}
            onHover={() => {}}
            onPick={() => {}}
          />
        </TooltipProvider>,
      ),
    );
  const circles = () => page.querySelectorAll("figure svg circle:not(button circle)");
  await draw(NaN);
  expect(page.innerHTML).not.toContain("NaN");
  const without = circles().length;
  await draw(20);
  expect(circles().length).toBe(without + 1);
  await act(async () => root.unmount());
});
