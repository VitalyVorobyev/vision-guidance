import { afterEach, expect, it, vi } from "vitest";
import { api } from "./client";

afterEach(() => vi.unstubAllGlobals());

it("sends a configuration's text to the server as written", async () => {
  const fetch = vi.fn(async (_url: string, _init: RequestInit) => new Response("{}"));
  vi.stubGlobal("fetch", fetch);
  await api.readConfig('{ "seed": 9007199254740993, "gate": 1e999 }');
  expect(fetch.mock.calls[0]![1].body).toBe('{"config":{ "seed": 9007199254740993, "gate": 1e999 }}');
});
