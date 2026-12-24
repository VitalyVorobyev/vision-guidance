/**
 * What the server says when it refuses a request (`ApiErrorBody`), turned into messages a person
 * can read; the raw body never reaches the screen.
 */
import type { ConfigError } from "../types/api";

/** Longest plain-text body shown as it is; anything longer is a page or a dump, not a message. */
const MAX_PLAIN_TEXT = 300;

/** A request the server refused (`status`), or that never got an answer (`status` null). */
export class ApiRequestError extends Error {
  readonly status: number | null;
  /** One entry per problem, in the server's order; never empty. */
  readonly problems: ConfigError[];
  /** The sentences of `problems`. */
  readonly messages: string[];

  /** A plain sentence is a problem of no setting. */
  constructor(status: number | null, reasons: (ConfigError | string)[]) {
    const problems = reasons.map((r) => (typeof r === "string" ? generalProblem(r) : r));
    const messages = problems.map((p) => p.text);
    super(messages.join("; "));
    this.problems = problems;
    this.name = "ApiRequestError";
    this.status = status;
    this.messages = messages;
  }

  /** The server read the request and refuses its content (not: is busy, broken or missing). */
  get refusesContent(): boolean {
    return this.status === 400 || this.status === 413 || this.status === 422;
  }
}

/** A problem that belongs to no setting of the scenario. */
export function generalProblem(text: string): ConfigError {
  return { path: "", text };
}

/** An entry of `validation_errors` with words in it, or null. */
function readProblem(entry: unknown): ConfigError | null {
  const { path, text } = (entry ?? {}) as Partial<Record<keyof ConfigError, unknown>>;
  if (typeof text !== "string" || text === "") return null;
  return { path: typeof path === "string" ? path : "", text };
}

/** The problems in an error response's body, or a sentence with the status when it has none. */
export function parseErrorBody(status: number, body: string): ConfigError[] {
  const text = body.trim();
  const noReason = [generalProblem(`The server answered with HTTP ${status} and gave no reason.`)];
  let parsed: unknown;
  try {
    parsed = JSON.parse(text);
  } catch {
    const readable = text !== "" && text.length <= MAX_PLAIN_TEXT && !text.startsWith("<") && !text.startsWith("{");
    return readable ? [generalProblem(text)] : noReason;
  }
  if (typeof parsed !== "object" || parsed === null) return noReason;
  const { error, validation_errors } = parsed as { error?: unknown; validation_errors?: unknown };
  const listed = Array.isArray(validation_errors)
    ? validation_errors.map(readProblem).filter((p) => p !== null)
    : [];
  if (listed.length > 0) return listed;
  return typeof error === "string" && error !== "" ? [generalProblem(error)] : noReason;
}

/** The messages to show for anything a request can throw. */
export function errorMessages(err: unknown): string[] {
  if (err instanceof ApiRequestError) return err.messages;
  return [err instanceof Error ? err.message : String(err)];
}
