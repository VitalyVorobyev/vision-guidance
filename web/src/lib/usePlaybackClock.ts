import { useEffect } from "react";
import { stepDtS, useGuidanceStore } from "../store/useGuidanceStore";

/**
 * Advances the playhead in real time: at speed s, one simulated second takes 1/s wall seconds,
 * whatever the step size. Mount once (App level) so playback survives switching workspace.
 */
export function usePlaybackClock(): void {
  const playing = useGuidanceStore((s) => s.playing);
  useEffect(() => {
    if (!playing) return;
    let raf = 0;
    let last = performance.now();
    let carry = 0; // fractional steps not yet applied
    const tick = (now: number) => {
      const st = useGuidanceStore.getState();
      if (!st.runData) {
        st.setPlaying(false);
        return;
      }
      // Clamp the elapsed time so a throttled background tab does not jump the playhead.
      const elapsedS = Math.min(0.1, (now - last) / 1000);
      last = now;
      carry += (elapsedS * st.playbackSpeed) / stepDtS(st.runData);
      const whole = Math.floor(carry);
      if (whole > 0) {
        carry -= whole;
        const lastIdx = st.runData.log.steps.length - 1;
        const next = st.stepIndex + whole;
        if (next >= lastIdx) {
          st.setStepIndex(lastIdx);
          st.setPlaying(false);
          return;
        }
        st.setStepIndex(next);
      }
      raf = requestAnimationFrame(tick);
    };
    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, [playing]);
}
