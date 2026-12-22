import { createElement } from "react";
import { renderToStaticMarkup } from "react-dom/server";
import { describe, expect, it } from "vitest";
import { ChoiceGroup } from "../components/ChoiceGroup";
import { nextRadioIndex, radioTabStop } from "./radioKeys";

describe("radio group keyboard", () => {
  it("moves with the arrow keys and wraps round", () => {
    expect(nextRadioIndex("ArrowRight", 0, 3)).toBe(1);
    expect(nextRadioIndex("ArrowDown", 2, 3)).toBe(0);
    expect(nextRadioIndex("ArrowLeft", 0, 3)).toBe(2);
    expect(nextRadioIndex("ArrowUp", 2, 3)).toBe(1);
    expect(nextRadioIndex("Enter", 1, 3)).toBeNull();
    expect(nextRadioIndex("ArrowRight", -1, 3)).toBeNull();
  });

  it("has one tab stop: the choice, or the first enabled option", () => {
    const options = [{ value: "a", disabled: true }, { value: "b" }, { value: "c" }];
    expect(radioTabStop(options, "c")).toBe("c");
    expect(radioTabStop(options, "")).toBe("b");
    expect(radioTabStop(options, "a")).toBe("b");
  });

  it("is what ChoiceGroup renders", () => {
    const html = renderToStaticMarkup(
      createElement(ChoiceGroup<"a" | "b" | "c">, {
        ariaLabel: "Letters",
        value: "b",
        options: [
          { value: "a", label: "A" },
          { value: "b", label: "B" },
          { value: "c", label: "C" },
        ],
        onValueChange: () => {},
      }),
    );
    expect(html.match(/tabindex="0"/g)).toHaveLength(1);
    expect(html).toMatch(/aria-checked="true"[^>]*tabindex="0"/i);
  });
});
