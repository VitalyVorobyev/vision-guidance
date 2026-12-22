/**
 * What the server says when it refuses a request (`vg-server`'s `ApiError`):
 * `{ "error": string, "validation_errors"?: string[] }`. Turned into messages a person can read;
 * the raw body never reaches the screen.
 */

/** Longest plain-text body shown as it is; anything longer is a page or a dump, not a message. */
const MAX_PLAIN_TEXT = 300;

/** A request the server refused (`status`), or that never got an answer (`status` null). */
export class ApiRequestError extends Error {
  readonly status: number | null;
  /** One entry per problem, in the server's order; never empty. */
  readonly messages: string[];

  constructor(status: number | null, messages: string[]) {
    super(messages.join("; "));
    this.name = "ApiRequestError";
    this.status = status;
    this.messages = messages;
  }

  /** The server read the request and refuses its content (not: is busy, broken or missing). */
  get refusesContent(): boolean {
    return this.status === 400 || this.status === 413 || this.status === 422;
  }
}

/** The messages in an error response's body, or a sentence with the status when it has none. */
export function parseErrorBody(status: number, body: string): string[] {
  const text = body.trim();
  const noReason = [`The server answered with HTTP ${status} and gave no reason.`];
  let parsed: unknown;
  try {
    parsed = JSON.parse(text);
  } catch {
    const readable = text !== "" && text.length <= MAX_PLAIN_TEXT && !text.startsWith("<") && !text.startsWith("{");
    return readable ? [text] : noReason;
  }
  if (typeof parsed !== "object" || parsed === null) return noReason;
  const { error, validation_errors } = parsed as { error?: unknown; validation_errors?: unknown };
  const listed = Array.isArray(validation_errors)
    ? validation_errors.filter((m): m is string => typeof m === "string" && m !== "")
    : [];
  if (listed.length > 0) return listed;
  return typeof error === "string" && error !== "" ? [error] : noReason;
}

/** The messages to show for anything a request can throw. */
export function errorMessages(err: unknown): string[] {
  if (err instanceof ApiRequestError) return err.messages;
  return [err instanceof Error ? err.message : String(err)];
}
