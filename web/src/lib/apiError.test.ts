import { afterEach, describe, expect, it, vi } from "vitest";
import { api } from "../api/client";
import { ApiRequestError, errorMessages, parseErrorBody } from "./apiError";

describe("parseErrorBody", () => {
  it("lists every validation error", () => {
    const body = JSON.stringify({ error: "a; b", validation_errors: ["dt_s must be > 0", "object_follow needs X"] });
    expect(parseErrorBody(400, body)).toEqual(["dt_s must be > 0", "object_follow needs X"]);
  });

  it("falls back to `error`", () => {
    expect(parseErrorBody(404, '{"error":"unknown run_id `r1`"}')).toEqual(["unknown run_id `r1`"]);
    expect(parseErrorBody(400, '{"error":"busy","validation_errors":[]}')).toEqual(["busy"]);
  });

  it("never shows raw JSON, a page or an empty message", () => {
    for (const body of ["", '{"detail":1}', "[1]", "null", '{"error":', "<!doctype html><html></html>", "x".repeat(400)]) {
      expect(parseErrorBody(500, body)).toEqual(["The server answered with HTTP 500 and gave no reason."]);
    }
    expect(parseErrorBody(400, "Invalid URL: bad step")).toEqual(["Invalid URL: bad step"]);
  });
});

describe("requests", () => {
  afterEach(() => vi.unstubAllGlobals());

  it("throw the server's messages with the status", async () => {
    const body = JSON.stringify({ error: "a; b", validation_errors: ["a", "b"] });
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
