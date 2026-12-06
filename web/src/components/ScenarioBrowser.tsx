/**
 * The scenario browser: every scenario grouped by what its experiment studies, searchable, with
 * a preview of the highlighted one (goal, pass criteria, pipeline, how it is simulated) before
 * it runs. Arrow keys move, Enter runs, Escape closes.
 */

import { useEffect, useMemo, useRef, useState } from "react";
import { Badge, Button, Dialog, Input } from "@vitavision/ui";
import { ArrowRight, Search } from "lucide-react";
import { useGuidanceStore } from "../store/useGuidanceStore";
import { useViewStore } from "../store/useViewStore";
import {
  FIDELITY_NAME,
  FIDELITY_TAG,
  experimentOf,
  filterScenarios,
  flatOrder,
  groupScenarios,
  moveHighlight,
  shortTitle,
} from "../lib/scenarioBrowser";
import type { ScenarioDescriptor } from "../types/api";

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
        </div>
        <h3 className="mt-1 text-sm font-semibold text-fg">{shortTitle(sc)}</h3>
        <div className="mt-1.5">
          <Tags sc={sc} />
        </div>
      </div>
      <section>
        <h4 className="text-[11px] font-semibold tracking-wide text-fg-muted uppercase">Goal</h4>
        <p className="mt-0.5 text-fg">{sc.goal || sc.description}</p>
      </section>
      {sc.success_criteria && sc.success_criteria.length > 0 && (
        <section>
          <h4 className="text-[11px] font-semibold tracking-wide text-fg-muted uppercase">Passes when</h4>
          <ul className="mt-0.5 list-disc pl-4 text-fg">
            {sc.success_criteria.map((c) => (
              <li key={c}>{c}</li>
            ))}
          </ul>
        </section>
      )}
      {sc.pipeline && sc.pipeline.length > 0 && (
        <section>
          <h4 className="text-[11px] font-semibold tracking-wide text-fg-muted uppercase">Pipeline</h4>
          <ol className="mt-1 flex flex-col gap-1">
            {sc.pipeline.map((st, i) => (
              <li key={st.stage} className="flex gap-2">
                <span className="w-4 shrink-0 text-right font-mono text-[11px] text-fg-muted">{i + 1}</span>
                <span>
                  <span className="font-medium text-fg">{st.label}</span>
                  {st.detail && <span className="text-fg-muted"> — {st.detail}</span>}
                </span>
              </li>
            ))}
          </ol>
        </section>
      )}
      {sc.fidelity_note && (
        <section>
          <h4 className="text-[11px] font-semibold tracking-wide text-fg-muted uppercase">How it is simulated</h4>
          <p className="mt-0.5 text-fg-muted">{sc.fidelity_note}</p>
        </section>
      )}
    </div>
  );
}

export function ScenarioBrowser() {
  const open = useViewStore((s) => s.browserOpen);
  const setOpen = useViewStore((s) => s.setBrowserOpen);
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const selectScenario = useGuidanceStore((s) => s.selectScenario);

  const [query, setQuery] = useState("");
  const [highlight, setHighlight] = useState<string | null>(activeScenario);
  const listRef = useRef<HTMLDivElement>(null);

  // Each opening starts from the scenario on screen, with an empty search.
  useEffect(() => {
    if (open) {
      setQuery("");
      setHighlight(activeScenario);
    }
  }, [open, activeScenario]);

  const groups = useMemo(() => groupScenarios(filterScenarios(scenarios, query)), [scenarios, query]);
  const order = useMemo(() => flatOrder(groups), [groups]);
  // Keep the highlight on a visible row.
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
      description="Each scenario is a preset experiment: choose one to load its defaults and run it."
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
          <div className="relative">
            <Search className="pointer-events-none absolute top-1/2 left-2 size-3.5 -translate-y-1/2 text-fg-muted" />
            <Input
              autoFocus
              value={query}
              onChange={(e) => setQuery(e.target.value)}
              placeholder="Search: laser, open loop, glare, moving…"
              aria-label="Search scenarios"
              aria-controls="scenario-browser-list"
              className="pl-7"
            />
          </div>
          <div
            id="scenario-browser-list"
            ref={listRef}
            role="listbox"
            aria-label="Scenarios"
            aria-activedescendant={current ? `sb-${current}` : undefined}
            className="min-h-0 flex-1 overflow-y-auto rounded-control border border-line"
          >
            {groups.length === 0 && <p className="p-3 text-[12px] text-fg-muted">No scenario matches “{query}”.</p>}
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
                      className={`flex cursor-pointer flex-col gap-1 border-b border-line/50 px-2.5 py-1.5 ${
                        hi ? "bg-signal text-white" : "text-fg hover:bg-fg/5"
                      }`}
                    >
                      <span className="flex items-baseline gap-2">
                        <span className="min-w-0 flex-1 text-[12px] leading-snug font-medium">{shortTitle(sc)}</span>
                        {onScreen && (
                          <span className={`text-[10px] ${hi ? "text-white/80" : "text-fg-muted"}`}>on screen</span>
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
