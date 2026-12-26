import { afterEach, expect, it, vi } from "vitest";
import { api } from "./client";

afterEach(() => vi.unstubAllGlobals());

it("sends a configuration's text to the server as written", async () => {
  const fetch = vi.fn(async (_url: string, _init: RequestInit) => new Response("{}"));
  vi.stubGlobal("fetch", fetch);
  await api.readConfig('{ "seed": 9007199254740993, "gate": 1e999 }', null);
  expect(fetch.mock.calls[0]![1].body).toBe('{"config":{ "seed": 9007199254740993, "gate": 1e999 }}');
  await api.readConfig('{ "seed": 9007199254740993 }', { name: "a \"b\"", content_hash: "00ff" });
  expect(fetch.mock.calls[1]![1].body).toBe(
    '{"config":{ "seed": 9007199254740993 },"cell":{"name":"a \\"b\\"","content_hash":"00ff"}}',
  );
  await api.readConfig("{}", null, true);
  expect(fetch.mock.calls[2]![1].body).toBe('{"config":{},"ignore_unknown_fields":true}');
});

it("names the cell in the URL of what belongs to it", async () => {
  const fetch = vi.fn(async (_url: string) => new Response("{}"));
  vi.stubGlobal("fetch", fetch);
  const cell = { name: "long arm (ü) 50%/&", content_hash: "00ff" };
  await api.robot(cell);
  await api.scenarioConfig("e4", cell);
  await api.robot(null);
  await api.scenarioConfig("e4", null);
  const urls = fetch.mock.calls.map(([url]) => url);
  expect(decodeURIComponent(urls[0]!.split("/")[3]!)).toBe(cell.name);
  expect(Object.fromEntries(new URL(urls[1]!, "http://x").searchParams)).toEqual({
    cell: cell.name,
    content_hash: cell.content_hash,
  });
  expect(urls.slice(2)).toEqual(["/api/robot", "/api/scenarios/e4/config"]);
});
