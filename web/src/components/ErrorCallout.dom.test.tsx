// @vitest-environment happy-dom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { expect, it, vi } from "vitest";
import { ErrorCallout } from "./ErrorCallout";

(globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;

it("shows the settings of a message one by one, and copies the message as the server wrote it", async () => {
  const message = 'Set in the cell\n  a.b = [1,2]\n  c = "d"\nThen run it';
  const page = document.body.appendChild(document.createElement("div"));
  const root = createRoot(page);
  await act(async () => root.render(<ErrorCallout title="Refused" messages={[message]} />));
  expect([...page.querySelectorAll("li")].map((li) => li.textContent)).toEqual(["a.b = [1,2]", 'c = "d"']);
  const writeText = vi.spyOn(navigator.clipboard, "writeText").mockResolvedValue();
  await act(async () => page.querySelector("button")!.click());
  expect(writeText).toHaveBeenCalledWith(message);
  await act(async () => root.render(<ErrorCallout title="Refused" messages={["one line"]} />));
  expect(page.querySelector("button")).toBeNull();
  await act(async () => root.unmount());
});
