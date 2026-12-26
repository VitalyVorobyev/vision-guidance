/**
 * What the server did not take from a configuration's JSON text as written. On request it ignores
 * fields it does not know, and a number can lie outside what its type or this page's numbers can
 * hold; both would otherwise go unnoticed, because the configuration that is left is valid.
 */

import type { ScenarioConfig } from "../types/api";
import { configFamily } from "./runFamily";

/** Fields the server leaves out of its answer when they are zero, empty or false. */
const LEFT_OUT_WHEN_EMPTY = new Set([
  "eih_dtilt_deg",
  "ext_d_mm",
  "ext_drot_deg",
  "lit_lens_psf",
  "detect_hidden_lines",
  "distractor_styles",
  "yaw_deg",
]);

/** Former names of fields, which the server still accepts and answers with the new ones. */
const RENAMED = new Map([
  ["use_ekf_delay_comp", "use_delay_filter"],
  ["ekf", "delay_filter"],
]);

/** Marks a number that `JSON.parse` would change, kept as it was written. */
const LITERAL = "\u0000number:";

/** JSON text's value, with the numbers this page cannot hold kept as written. */
function parseKeepingLiterals(text: string): unknown {
  const marked = text.replace(/"(?:[^"\\]|\\.)*"|-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?/g, (token) => {
    if (token.startsWith('"')) return token;
    const value = Number(token);
    const lost =
      !Number.isFinite(value) ||
      (/^-?\d+$/.test(token) && !Number.isSafeInteger(value)) ||
      (value === 0 && /[1-9]/.test(token.split(/e/i)[0]!));
    return lost ? JSON.stringify(LITERAL + token) : token;
  });
  return JSON.parse(marked);
}

function isObject(v: unknown): v is Record<string, unknown> {
  return typeof v === "object" && v !== null && !Array.isArray(v);
}

function isEmpty(v: unknown): boolean {
  return v === 0 || v === false || (Array.isArray(v) && v.every(isEmpty));
}

function sameNumber(written: string, read: unknown): boolean {
  return (
    /^-?\d+$/.test(written) && typeof read === "number" && Number.isInteger(read) && BigInt(written) === BigInt(read)
  );
}

/**
 * A run's log holds a single-precision setting with all its double-precision digits
 * (0.30000001192092896); the server answers with the shortest text for the same value (0.3). Any
 * other difference, also a tiny one in a double-precision setting, is a change.
 */
function sameSinglePrecision(written: unknown, read: unknown): boolean {
  return (
    typeof written === "number" &&
    typeof read === "number" &&
    !Number.isInteger(written) &&
    Math.fround(read) === written &&
    String(read).length < String(written).length
  );
}

function short(v: unknown): string {
  const text = typeof v === "string" && v.startsWith(LITERAL) ? v.slice(LITERAL.length) : (JSON.stringify(v) ?? "nothing");
  return text.length > 60 ? `${text.slice(0, 57)}…` : text;
}

function compare(written: unknown, read: unknown, path: string, notes: string[]): void {
  if (isObject(written) && isObject(read)) {
    for (const [key, value] of Object.entries(written)) {
      const at = path ? `${path}.${key}` : key;
      const now = RENAMED.get(key);
      if (key in read) compare(value, read[key], at, notes);
      else if (now !== undefined && now in read) {
        notes.push(`${at} is the former name of ${now}; its value was used.`);
        compare(value, read[now], at, notes);
      }
      // An optional field set to null is left out of the answer too.
      else if (value !== null && !(LEFT_OUT_WHEN_EMPTY.has(key) && isEmpty(value))) {
        notes.push(`${at} was ignored: the server knows no such field here.`);
      }
    }
    return;
  }
  if (Array.isArray(written) && Array.isArray(read) && written.length === read.length) {
    written.forEach((value, i) => compare(value, read[i], `${path}[${i}]`, notes));
    return;
  }
  const same =
    typeof written === "string" && written.startsWith(LITERAL)
      ? sameNumber(written.slice(LITERAL.length), read)
      : written === read || sameSinglePrecision(written, read);
  if (!same) notes.push(`${path} was read as ${short(read)} instead of ${short(written)}.`);
}

/** One sentence per entry of `text` that `config`, the server's reading of it, ignores or changes. */
export function readNotes(text: string, config: unknown): string[] {
  const notes: string[] = [];
  compare(parseKeepingLiterals(text), config, "", notes);
  return notes;
}

/** What a reader of a valid configuration may take for something else; as `ScenarioConfig::notes`. */
export function configNotes(config: ScenarioConfig): string[] {
  const { max_yaw_rms_deg: yaw, max_normal_rms_deg: normal } = config.gate;
  return configFamily(config) === "laser" && yaw != null && normal == null
    ? [
        "gate.max_yaw_rms_deg limits the rotation about the surface normal. The normal error has no limit; gate.max_normal_rms_deg sets one.",
      ]
    : [];
}
