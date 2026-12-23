/**
 * The newest request of one kind. A newer one takes the place of the one before: that one is
 * aborted, so its answer is dropped and the server ends its work.
 */
export class Latest {
  private current: AbortController | null = null;

  /** Abort the request before and begin a new one. An answer counts only until this is aborted. */
  start(): AbortSignal {
    this.stop();
    this.current = new AbortController();
    return this.current.signal;
  }

  /** Abort the request, if there is one. */
  stop(): void {
    this.current?.abort();
    this.current = null;
  }
}
