import { useEffect, useState } from "react";
import { Badge, Button, Callout, Section } from "@vitavision/ui";
import { Check, Copy, Compass } from "lucide-react";
import { api } from "../api/client";
import { useGuidanceStore } from "../store/useGuidanceStore";
import type { MapMakerReport, MapMakerSeverity } from "../types/api";

function severityTone(sev: MapMakerSeverity): "normal" | "warning" | "defect" {
  if (sev === "critical") return "defect";
  if (sev === "warning") return "warning";
  return "normal";
}

const fixed = (v: number | undefined, digits: number, unit = "") =>
  v == null ? "not measured" : `${v.toFixed(digits)}${unit}`;

export function MapMakerTab() {
  // The server has no run for a log that it cannot draw.
  const noScene = useGuidanceStore((s) => s.runData?.no_scene);
  const runId = useGuidanceStore((s) => (s.runData?.no_scene === undefined ? (s.runData?.run_id ?? null) : null));
  const [report, setReport] = useState<MapMakerReport | null>(null);
  const [error, setError] = useState<string | null>(null);
  const [loading, setLoading] = useState(false);
  const [copied, setCopied] = useState(false);

  useEffect(() => {
    if (!runId) {
      setReport(null);
      return;
    }
    let cancelled = false;
    setLoading(true);
    setError(null);
    api
      .mapmaker(runId)
      .then((rep) => {
        if (!cancelled) setReport(rep);
      })
      .catch((err) => {
        if (!cancelled) setError(err instanceof Error ? err.message : String(err));
      })
      .finally(() => {
        if (!cancelled) setLoading(false);
      });
    return () => {
      cancelled = true;
    };
  }, [runId]);

  if (noScene !== undefined) {
    return (
      <Callout tone="info" title="No MapMaker digest: only the log of this run is shown">
        {noScene}
      </Callout>
    );
  }

  if (!runId) {
    return (
      <Callout tone="info" title="No active run">
        Run any scenario to inspect calibrated MEANDER MapMaker telemetry and supervisory recommendations.
      </Callout>
    );
  }

  if (loading && !report) {
    return <p className="text-xs text-ink-dim">Building geometric MapMaker digest...</p>;
  }

  if (error) {
    return (
      <Callout tone="error" title="MapMaker error">
        {error}
      </Callout>
    );
  }

  if (!report) return null;

  const d = report.telemetry_digest;

  const copyMap = () => {
    navigator.clipboard?.writeText(report.text_map).catch(() => {});
    setCopied(true);
    window.setTimeout(() => setCopied(false), 1500);
  };

  return (
    <div className="space-y-3 text-xs">
      <Section title="MEANDER Observable Telemetry">
        <div className="grid grid-cols-2 gap-1.5 text-[11px]">
          <div className="rounded border border-line bg-panel px-2 py-1">
            <span className="text-ink-dim">Usable Obs</span>
            <div className="font-mono font-medium">{fixed(d.usable_obs_pct, 1, "%")}</div>
          </div>
          <div className="rounded border border-line bg-panel px-2 py-1">
            <span className="text-ink-dim">Mean / Min Quality</span>
            <div className="font-mono font-medium">
              {fixed(d.mean_quality, 2)} / {fixed(d.min_quality, 2)}
            </div>
          </div>
          <div className="rounded border border-line bg-panel px-2 py-1">
            <span className="text-ink-dim">Peak Latency</span>
            <div className="font-mono font-medium">{fixed(d.peak_age_ms, 1, " ms")}</div>
          </div>
          <div className="rounded border border-line bg-panel px-2 py-1">
            <span className="text-ink-dim">Min manipulability / at a motion limit</span>
            <div className="font-mono font-medium">
              {d.min_manipulability.toFixed(3)} / {d.saturation_pct.toFixed(0)}%
            </div>
          </div>
        </div>
      </Section>

      <Section title={`Supervisory Findings (${report.findings.length})`}>
        <div className="space-y-2">
          {report.findings.map((f) => (
            <div key={f.code} className="rounded border border-line bg-panel p-2">
              <div className="flex items-center justify-between gap-1.5">
                <span className="font-medium text-ink">{f.title}</span>
                <Badge tone={severityTone(f.severity)}>{f.severity}</Badge>
              </div>
              <p className="mt-1 text-[11px] text-ink-dim">{f.evidence}</p>
            </div>
          ))}
        </div>
      </Section>

      {report.recommended_actions.length > 0 && (
        <Section title="Recommended Actions">
          <div className="space-y-2">
            {report.recommended_actions.map((a) => (
              <div key={a.id} className="rounded border border-line bg-panel p-2">
                <div className="flex items-center gap-1.5 font-medium text-ink">
                  <Compass className="h-3.5 w-3.5 text-accent" />
                  <span>{a.label}</span>
                </div>
                <p className="mt-1 text-[11px] text-ink-dim">{a.rationale}</p>
                <pre className="mt-1.5 overflow-x-auto rounded bg-surface px-1.5 py-1 font-mono text-[10px] text-ink-dim">
                  {JSON.stringify(a.config_patch)}
                </pre>
              </div>
            ))}
          </div>
        </Section>
      )}

      <Section title="Geometric Text Map (Truth-Free)">
        <div className="space-y-1.5">
          <div className="flex justify-end">
            <Button size="sm" variant="ghost" onClick={copyMap}>
              {copied ? <Check className="mr-1 h-3 w-3" /> : <Copy className="mr-1 h-3 w-3" />}
              {copied ? "Copied" : "Copy map"}
            </Button>
          </div>
          <pre className="overflow-x-auto whitespace-pre-wrap rounded border border-line bg-panel p-2 font-mono text-[10px] leading-relaxed text-ink">
            {report.text_map}
          </pre>
        </div>
      </Section>
    </div>
  );
}
