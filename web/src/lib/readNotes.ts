/**
 * What the server did not take from a configuration's JSON text as written: a number can lie outside
 * what its type or this page's numbers can hold, which would otherwise go unnoticed, because the
 * configuration that is left is valid. Settings that the server does not know are not compared
 * here: it names them itself.
 */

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

/**
 * The older forms have the settings of the task beside those that every task has. Their values are
 * compared too, under the names in the text.
 */
function compareOlderForm({ task: _, ...written }: Record<string, unknown>, read: Record<string, unknown>, notes: string[]): void {
  const block = read.task as Record<string, unknown>;
  notes.push(`The text has the form of an older version. The settings of task ${String(block.kind)} now stand in the block "task".`);
  compare(written, read, "", notes);
  compare(written, block, "", notes);
  // These two were blocks of their own, and one setting has another name.
  for (const name of ["pose_reach", "object_follow"]) if (isObject(written[name])) compare(written[name], block, name, notes);
  if ("set_point_height_m" in written && "height_m" in block) compare(written.set_point_height_m, block.height_m, "set_point_height_m", notes);
}

/**
 * One sentence per entry of `text` that `config`, the server's reading of it, changes. A setting
 * that begins one of the sentences in `told`, which are the server's own, is not named again.
 */
export function readNotes(text: string, config: unknown, told: readonly string[] = []): string[] {
  const notes: string[] = [];
  const written = parseKeepingLiterals(text);
  if (isObject(written) && !isObject(written.task) && isObject(config) && isObject(config.task)) compareOlderForm(written, config, notes);
  else compare(written, config, "", notes);
  const setting = (note: string) => note.split(/[ .[]/, 1)[0];
  const known = new Set(told.map(setting));
  return notes.filter((note) => !known.has(setting(note)));
}
