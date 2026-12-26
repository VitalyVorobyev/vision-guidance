import { afterEach, describe, expect, it, vi } from "vitest";
import { api } from "../api/client";
import refused from "../types/__fixtures__/configRefused";
import { ApiRequestError, errorMessages, generalProblem, parseErrorBody } from "./apiError";

describe("parseErrorBody", () => {
  it("lists every validation error with its setting", () => {
    expect(parseErrorBody(400, JSON.stringify(refused))).toEqual(refused.validation_errors);
    expect(refused.validation_errors.map((e) => e.path)).toEqual(["dt_s", "task.part_elevation_mm"]);
  });

  it("keeps the words of an entry without a path and drops an entry without words", () => {
    const body = JSON.stringify({ error: "a", validation_errors: [{ text: "a" }, { path: "dt_s" }, null, 3] });
    expect(parseErrorBody(400, body)).toEqual([{ path: "", text: "a" }]);
  });

  it("falls back to `error`", () => {
    expect(parseErrorBody(404, '{"error":"unknown run_id `r1`"}')).toEqual([generalProblem("unknown run_id `r1`")]);
    expect(parseErrorBody(400, '{"error":"busy","validation_errors":[]}')).toEqual([generalProblem("busy")]);
  });

  it("never shows raw JSON, a page or an empty message", () => {
    for (const body of ["", '{"detail":1}', "[1]", "null", '{"error":', "<!doctype html><html></html>", "x".repeat(400)]) {
      expect(parseErrorBody(500, body)).toEqual([generalProblem("The server answered with HTTP 500 and gave no reason.")]);
    }
    expect(parseErrorBody(400, "Invalid URL: bad step")).toEqual([generalProblem("Invalid URL: bad step")]);
  });
});

describe("requests", () => {
  afterEach(() => vi.unstubAllGlobals());

  it("throw the server's messages with the status", async () => {
    const body = JSON.stringify({ error: "a; b", validation_errors: [{ path: "dt_s", text: "a" }, { path: "", text: "b" }] });
    vi.stubGlobal("fetch", async () => new Response(body, { status: 400 }));
    const err = await api.robot(null).catch((e: unknown) => e);
    expect(err).toBeInstanceOf(ApiRequestError);
    expect(err).toMatchObject({ status: 400, messages: ["a", "b"], refusesContent: true });
    expect(errorMessages(err)).toEqual(["a", "b"]);
  });

  it("say so when there is no server", async () => {
    vi.stubGlobal("fetch", async () => {
      throw new TypeError("Failed to fetch");
    });
    const err = await api.robot(null).catch((e: unknown) => e);
    expect(err).toMatchObject({ status: null, refusesContent: false });
    expect(errorMessages(err)[0]).toContain("Cannot reach the Studio server");
  });
});

describe("which answers refuse the request's content", () => {
  it("are 400, 413 and 422, not a busy, failing or missing server", () => {
    const refusing = [400, 403, 404, 413, 422, 429, 500, null].filter((s) => new ApiRequestError(s, ["x"]).refusesContent);
    expect(refusing).toEqual([400, 413, 422]);
  });
});
