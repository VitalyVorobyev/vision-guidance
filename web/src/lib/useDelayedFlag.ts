import { useEffect, useState } from "react";

/** `flag`, but only becomes true after it has stayed true for `delayMs`; falls immediately. */
export function useDelayedFlag(flag: boolean, delayMs: number): boolean {
  const [shown, setShown] = useState(false);
  useEffect(() => {
    if (!flag) {
      setShown(false);
      return;
    }
    const t = window.setTimeout(() => setShown(true), delayMs);
    return () => window.clearTimeout(t);
  }, [flag, delayMs]);
  return shown;
}
