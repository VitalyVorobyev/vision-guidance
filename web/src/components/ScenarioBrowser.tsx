/**
 * Visual scenario browser: Curated Experiments vs. Regression Suite, searchable, with visual
 * sensor/workpiece schematics and concise pass-gate / pipeline badges.
 */

import { useEffect, useMemo, useRef, useState } from "react";
import { Badge, Button, Dialog, Input, Tooltip } from "@vitavision/ui";
import { ArrowRight, Search } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { useViewStore } from "../store/useViewStore";
import {
  FIDELITY_NAME,
  FIDELITY_TAG,
  experimentOf,
  filterByBucket,
  filterScenarios,
  flatOrder,
  groupScenarios,
  moveHighlight,
  scenarioBucket,
  shortTitle,
  type ScenarioBucket,
} from "../lib/scenarioBrowser";
import type { ScenarioDescriptor } from "../types/api";
import { ScenarioSchematic } from "./WorkpieceGlyph";

function Tags({ sc, inverted = false }: { sc: ScenarioDescriptor; inverted?: boolean }) {
  return (
    <span className="flex flex-wrap gap-1">
      {(sc.tags ?? []).map((t) => (
        <span
          key={t}
          className={`rounded px-1 py-px text-[10px] leading-tight whitespace-nowrap ${
            inverted ? "bg-white/15 text-white/90" : "bg-fg/6 text-fg-muted"
          }`}
        >
          {t}
        </span>
      ))}
    </span>
  );
}

function Preview({ sc }: { sc: ScenarioDescriptor }) {
  return (
    <div className="flex flex-col gap-3 text-[12px] leading-snug">
      <div>
        <div className="flex items-center gap-2">
          <span className="font-mono text-[11px] text-fg-muted">{experimentOf(sc)}</span>
          <Badge tone="info">{FIDELITY_NAME[sc.fidelity] ?? sc.fidelity}</Badge>
          <Badge tone="normal">
            {scenarioBucket(sc) === "curated" ? "Experiment" : "Suite check"}
          </Badge>
        </div>
        <h3 className="mt-1 text-sm font-semibold text-fg">{shortTitle(sc)}</h3>
      </div>

      <ScenarioSchematic sc={sc} />

      <section>
        <h4 className="text-[11px] font-semibold tracking-wide text-fg-muted uppercase">Goal</h4>
        <p className="mt-0.5 line-clamp-4 text-fg">{sc.goal || sc.description}</p>
      </section>

      {sc.success_criteria && sc.success_criteria.length > 0 && (
        <section>
          <h4 className="text-[11px] font-semibold tracking-wide text-fg-muted uppercase">Pass gates</h4>
          <div className="mt-1 flex flex-wrap gap-1.5">
            {sc.success_criteria.map((c) => (
              <span
                key={c}
                className="rounded-control border border-line bg-ground/60 px-2 py-0.5 font-mono text-[11px] text-fg"
              >
                {c}
              </span>
            ))}
          </div>
        </section>
      )}

      {sc.pipeline && sc.pipeline.length > 0 && (
        <section>
          <h4 className="text-[11px] font-semibold tracking-wide text-fg-muted uppercase">
            Pipeline <span className="font-normal lowercase">(hover stage for details)</span>
          </h4>
          <div className="mt-1 flex flex-wrap items-center gap-1">
            {sc.pipeline.map((st, i) => (
              <span key={st.stage} className="flex items-center gap-1">
                <Tooltip content={st.detail || st.label}>
                  <span className="cursor-help rounded-control border border-line bg-surface px-2 py-1 text-[11px] font-medium text-fg hover:border-fg-muted/60">
                    {st.label}
                  </span>
                </Tooltip>
                {i < sc.pipeline!.length - 1 && (
                  <ArrowRight className="size-3 shrink-0 text-fg-muted" aria-hidden />
                )}
              </span>
            ))}
          </div>
        </section>
      )}
    </div>
  );
}

const BUCKET_OPTIONS: { id: ScenarioBucket; label: string }[] = [
  { id: "curated", label: "Experiments" },
  { id: "suite", label: "Suite" },
  { id: "all", label: "All" },
];

export function ScenarioBrowser() {
  const open = useViewStore((s) => s.browserOpen);
  const setOpen = useViewStore((s) => s.setBrowserOpen);
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const selectScenario = useGuidanceStore((s) => s.selectScenario);

  const [bucket, setBucket] = useState<ScenarioBucket>("curated");
  const [query, setQuery] = useState("");
  const [highlight, setHighlight] = useState<string | null>(activeScenario);
  const listRef = useRef<HTMLDivElement>(null);

  useEffect(() => {
    if (open) {
      setQuery("");
      setHighlight(activeScenario);
      const activeMeta = scenarios.find((s) => s.slug === activeScenario);
      if (activeMeta && scenarioBucket(activeMeta) === "suite") {
        setBucket("all");
      } else {
        setBucket("curated");
      }
    }
  }, [open, activeScenario, scenarios]);

  const groups = useMemo(
    () => groupScenarios(filterScenarios(filterByBucket(scenarios, bucket), query)),
    [scenarios, bucket, query],
  );
  const order = useMemo(() => flatOrder(groups), [groups]);
  const current = highlight && order.includes(highlight) ? highlight : (order[0] ?? null);
  const preview = scenarios.find((s) => s.slug === current);

  useEffect(() => {
    if (!current) return;
    listRef.current?.querySelector(`[data-slug="${current}"]`)?.scrollIntoView({ block: "nearest" });
  }, [current]);

  const run = (slug: string | null) => {
    if (!slug) return;
    setOpen(false);
    if (slug !== activeScenario) selectScenario(slug);
  };

  const onKeyDown = (e: React.KeyboardEvent) => {
    if (e.key === "ArrowDown" || e.key === "ArrowUp") {
      e.preventDefault();
      setHighlight(moveHighlight(order, current, e.key === "ArrowDown" ? 1 : -1));
    } else if (e.key === "Enter") {
      e.preventDefault();
      run(current);
    }
  };

  return (
    <Dialog
      open={open}
      onOpenChange={setOpen}
      title="Scenarios"
      description="Choose a research experiment or regression suite check."
      className="w-[min(960px,94vw)] max-w-none"
      footer={
        <>
          <span className="mr-auto hidden text-[11px] text-fg-muted sm:inline">
            ↑ ↓ to move · Enter to run · Esc to close
          </span>
          <Button variant="secondary" size="sm" onClick={() => setOpen(false)}>
            Cancel
          </Button>
          <Button size="sm" onClick={() => run(current)} disabled={!current}>
            {current === activeScenario ? "Back to this scenario" : "Run this scenario"}
            <ArrowRight className="size-3.5" />
          </Button>
        </>
      }
    >
      <div className="grid h-[min(560px,62vh)] grid-cols-[minmax(0,5fr)_minmax(0,6fr)] gap-4" onKeyDown={onKeyDown}>
        <div className="flex min-h-0 flex-col gap-2">
          <div className="flex items-center gap-2">
            <div className="relative min-w-0 flex-1">
              <Search className="pointer-events-none absolute top-1/2 left-2 size-3.5 -translate-y-1/2 text-fg-muted" />
              <Input
                autoFocus
                value={query}
                onChange={(e) => setQuery(e.target.value)}
                placeholder="Search: laser, glare, moving…"
                aria-label="Search scenarios"
                aria-controls="scenario-browser-list"
                className="pl-7"
              />
            </div>
            <div className="flex shrink-0 rounded-control border border-line bg-ground/60 p-0.5 text-[11px]">
              {BUCKET_OPTIONS.map((opt) => (
                <button
                  key={opt.id}
                  type="button"
                  onClick={() => setBucket(opt.id)}
                  className={`rounded px-2 py-0.5 font-medium transition-colors ${
                    bucket === opt.id
                      ? "bg-signal text-white"
                      : "text-fg-muted hover:text-fg"
                  }`}
                >
                  {opt.label}
                </button>
              ))}
            </div>
          </div>
          <div
            id="scenario-browser-list"
            ref={listRef}
            role="listbox"
            aria-label="Scenarios"
            aria-activedescendant={current ? `sb-${current}` : undefined}
            className="min-h-0 flex-1 overflow-y-auto rounded-control border border-line"
          >
            {groups.length === 0 && (
              <p className="p-3 text-[12px] text-fg-muted">No scenario matches “{query}”.</p>
            )}
            {groups.map((g) => (
              <div key={g.experiment} role="group" aria-label={g.heading}>
                <div className="sticky top-0 z-10 border-b border-line bg-surface px-2.5 py-1 text-[11px] font-semibold text-fg">
                  {g.heading}
                </div>
                {g.items.map((sc) => {
                  const hi = sc.slug === current;
                  const onScreen = sc.slug === activeScenario;
                  return (
                    <div
                      key={sc.slug}
                      id={`sb-${sc.slug}`}
                      data-slug={sc.slug}
                      role="option"
                      aria-selected={hi}
                      onMouseEnter={() => setHighlight(sc.slug)}
                      onClick={() => run(sc.slug)}
                      className={`flex cursor-pointer items-center gap-2 border-b border-line/50 px-2.5 py-1.5 ${
                        hi ? "bg-signal text-white" : "text-fg hover:bg-fg/5"
                      }`}
                    >
                      <ScenarioSchematic sc={sc} compact inverted={hi} />
                      <div className="flex min-w-0 flex-1 flex-col gap-0.5">
                        <span className="flex items-baseline gap-2">
                          <span className="min-w-0 flex-1 truncate text-[12px] leading-snug font-medium">
                            {shortTitle(sc)}
                          </span>
                          {onScreen && (
                            <span className={`text-[10px] ${hi ? "text-white/80" : "text-fg-muted"}`}>
                              active
                            </span>
                          )}
                          <span
                            className={`shrink-0 font-mono text-[10px] ${hi ? "text-white/80" : "text-fg-muted"}`}
                            title={FIDELITY_NAME[sc.fidelity]}
                          >
                            {FIDELITY_TAG[sc.fidelity] ?? sc.fidelity}
                          </span>
                        </span>
                        <Tags sc={sc} inverted={hi} />
                      </div>
                    </div>
                  );
                })}
              </div>
            ))}
          </div>
        </div>
        <div className="min-h-0 overflow-y-auto pr-1">
          {preview ? <Preview sc={preview} /> : <p className="text-[12px] text-fg-muted">Nothing selected.</p>}
        </div>
      </div>
    </Dialog>
  );
}

/** Header button naming the scenario on screen; opens the browser. */
export function ScenarioButton() {
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const setOpen = useViewStore((s) => s.setBrowserOpen);
  const sc = scenarios.find((s) => s.slug === activeScenario);
  return (
    <button
      type="button"
      onClick={() => setOpen(true)}
      className="flex min-w-0 items-center gap-1.5 rounded-control border border-line px-2 py-1 text-xs text-fg hover:bg-fg/5 focus-visible:outline-2 focus-visible:outline-signal"
      title="Browse scenarios"
      aria-haspopup="dialog"
    >
      <span className="font-mono text-[11px] text-fg-muted">{sc ? experimentOf(sc) : "…"}</span>
      <span className="truncate font-medium">{sc ? shortTitle(sc) : "Scenarios"}</span>
      <span className="text-fg-muted" aria-hidden>
        ▾
      </span>
    </button>
  );
}
