import { useEffect, useRef, useState } from "react";
import { Badge, Button, Tabs, Tooltip, toast } from "@vitavision/ui";
import {
  AlertTriangle,
  CheckCircle2,
  CircleHelp,
  Copy,
  Download,
  FolderOpen,
  Loader2,
  Play,
  RefreshCw,
  Save,
  Trash2,
  Upload,
} from "lucide-react";
import { generalProblem } from "../lib/apiError";
import { cellKey } from "../lib/cells";
import { fidelityOf, keptNames, keptTexts } from "../lib/runFamily";
import { useEditorStore, type ConfigCheck, type EditorSection, buildCliCommand, slugifyTitle } from "../store/useEditorStore";
import { useCellStore } from "../store/useCellStore";
import { useGuidanceStore } from "../store/useGuidanceStore";
import type { ConfigError } from "../types/api";
import { EditorPreview3D } from "./EditorPreview3D";
import { CellNotesCallout, CellNotice } from "./CellMenu";
import { ErrorCallout } from "./ErrorCallout";
import { AllSettingsSection } from "./editor/AllSettingsSection";
import { ControlSection } from "./editor/ControlSection";
import { SceneSection } from "./editor/SceneSection";
import { SensorsSection } from "./editor/SensorsSection";
import { TaskSection } from "./editor/TaskSection";

const SECTIONS: { id: EditorSection; label: string }[] = [
  { id: "task", label: "Task" },
  { id: "scene", label: "Scene" },
  { id: "sensors", label: "Sensors" },
  { id: "control", label: "Control" },
  { id: "all", label: "All settings" },
  { id: "json", label: "JSON" },
];

const NO_PROBLEMS: ConfigError[] = [];

/** The verdict on the draft, in one word; the messages are listed above the form. */
function CheckBadge({ check, partlyRead }: { check: ConfigCheck; partlyRead: boolean }) {
  const [tone, Icon, label, tip] =
    check.state === "valid"
      ? partlyRead
        ? (["warning", AlertTriangle, "Valid, see note", "The server accepts what it read, which differs from the JSON."] as const)
        : (["normal", CheckCircle2, "Valid", "The server accepts this configuration."] as const)
      : check.state === "checking"
        ? (["neutral", Loader2, "Checking", "Waiting for the server's verdict on this configuration."] as const)
        : check.state === "invalid"
          ? (["defect", AlertTriangle, "Invalid", check.messages.join(" · ")] as const)
          : (["warning", CircleHelp, "Not checked", check.messages.join(" · ")] as const);
  return (
    <Tooltip content={tip}>
      <span className="inline-flex" role="status" data-testid="config-check" data-state={check.state}>
        <Badge tone={tone}>
          <span className="inline-flex items-center gap-1">
            <Icon className={`size-3 ${check.state === "checking" ? "animate-spin" : ""}`} aria-hidden /> {label}
          </span>
        </Badge>
      </span>
    </Tooltip>
  );
}

export function ScenarioEditor() {
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const activeScenario = useGuidanceStore((s) => s.activeScenario);
  const running = useGuidanceStore((s) => s.running);
  const runError = useGuidanceStore((s) => (s.error?.source === "editor" ? s.error.messages : null));
  const runCustomConfig = useGuidanceStore((s) => s.runCustomConfig);
  const dismissEditorError = useGuidanceStore((s) => s.dismissEditorError);

  const draft = useEditorStore((s) => s.draft);
  const rawJson = useEditorStore((s) => s.rawJson);
  const loads = useEditorStore((s) => s.loads);
  const entry = useEditorStore((s) => s.entry);
  const notes = useEditorStore((s) => s.notes);
  const remarks = useEditorStore((s) => s.remarks);
  const kept = useEditorStore((s) => s.kept);
  const changeError = useEditorStore((s) => s.changeError);
  const loadingConfig = useEditorStore((s) => s.loadingConfig);
  const activeSection = useEditorStore((s) => s.activeSection);
  const savedScenarios = useEditorStore((s) => s.savedScenarios);
  const preview = useEditorStore((s) => s.preview);
  const serverCheck = useEditorStore((s) => s.check);
  const loadError = useEditorStore((s) => s.loadError);
  const saveError = useEditorStore((s) => s.saveError);

  const setActiveSection = useEditorStore((s) => s.setActiveSection);
  const loadPreset = useEditorStore((s) => s.loadPreset);
  const openText = useEditorStore((s) => s.openText);
  const openSaved = useEditorStore((s) => s.openSaved);
  const readText = useEditorStore((s) => s.readText);
  const updateDraft = useEditorStore((s) => s.updateDraft);
  const setRawJson = useEditorStore((s) => s.setRawJson);
  const formatRawJson = useEditorStore((s) => s.formatRawJson);
  const resetDraft = useEditorStore((s) => s.resetDraft);
  const saveCurrent = useEditorStore((s) => s.saveCurrent);
  const deleteSaved = useEditorStore((s) => s.deleteSaved);
  const requestPreview = useEditorStore((s) => s.requestPreview);

  const cell = useCellStore((s) => s.selected);

  const fileInputRef = useRef<HTMLInputElement | null>(null);
  /** Fields of the form of all settings whose input is not in the draft. */
  const [unread, setUnread] = useState<string[]>([]);
  const [chosenSavedId, setSelectedSavedId] = useState("");
  // Another tab can delete or replace it.
  const selectedSavedId = savedScenarios.some((s) => s.id === chosenSavedId) ? chosenSavedId : "";

  useEffect(() => {
    // After a failure the user retries; without this guard a missing server is asked in a loop.
    if (!draft && !entry && !loadingConfig && !loadError) {
      void loadPreset(activeScenario);
    }
  }, [draft, entry, loadingConfig, loadError, activeScenario, loadPreset]);

  // While the JSON text is not the draft, the verdict is about the text.
  const check: ConfigCheck = !entry
    ? serverCheck
    : entry.state === "reading"
      ? { state: "checking" }
      : entry.state === "refused"
        ? { state: "invalid", messages: entry.messages, problems: entry.messages.map(generalProblem) }
        : { state: "unavailable", messages: entry.messages };
  const unknownFields = entry?.state === "refused" && entry.unknownFields === true;
  /** The draft, when it is what the user sees; saving or running an older one would mislead. */
  const current = entry ? null : draft;

  const handleExport = () => {
    if (!current) return;
    const blob = new Blob([`${JSON.stringify(current, null, 2)}\n`], {
      type: "application/json",
    });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `${slugifyTitle(current.custom_title?.trim() || current.id)}.json`;
    a.click();
    URL.revokeObjectURL(url);
  };

  const handleImportFile = async (e: React.ChangeEvent<HTMLInputElement>) => {
    const file = e.target.files?.[0];
    if (!file) return;
    dismissEditorError();
    try {
      await openText(await file.text());
      // Otherwise the messages above the form say what is wrong with the file.
      if (!useEditorStore.getState().entry) toast({ title: `Loaded ${file.name}`, tone: "success" });
    } catch (err) {
      toast({ title: err instanceof Error ? err.message : String(err), tone: "error" });
    } finally {
      e.target.value = "";
    }
  };

  const handleCopyCli = async () => {
    if (!current) return;
    const cells = useCellStore.getState().list?.cells ?? [];
    const built_in = cells.some((c) => c.built_in && cellKey(c.id) === cellKey(cell));
    const cmd = buildCliCommand(current, cell && { name: cell.name, built_in });
    await navigator.clipboard.writeText(cmd);
    toast({ title: "CLI command copied", description: cmd, tone: "info" });
  };

  return (
    <div className="flex h-full min-h-0 flex-col bg-ground">
      {/* Header bar */}
      <div className="flex flex-wrap items-center justify-between gap-2 border-b border-line bg-surface px-3 py-2">
        <div className="flex flex-wrap items-center gap-2">
          <label className="sr-only" htmlFor="editor-preset-select">
            Base preset
          </label>
          <select
            id="editor-preset-select"
            aria-label="Load preset template"
            value={draft?.id ?? activeScenario}
            onChange={(e) => {
              dismissEditorError();
              void loadPreset(e.target.value);
            }}
            className="h-7 rounded-control border border-line bg-ground px-2 text-xs text-fg focus:border-signal focus:outline-none"
          >
            {/* Without an entry of its own the list would name its first preset. */}
            {draft && !scenarios.some((s) => s.slug === draft.id) && (
              <option value={draft.id} disabled>
                {draft.id}
              </option>
            )}
            {scenarios.map((s) => (
              <option key={s.slug} value={s.slug}>
                {s.title}
              </option>
            ))}
          </select>

          <input
            type="text"
            aria-label="Custom scenario title"
            placeholder="Custom scenario title…"
            value={draft?.custom_title ?? ""}
            disabled={!current}
            aria-invalid={check.state === "invalid" && check.problems.some((p) => p.path === "custom_title")}
            onChange={(e) => {
              const val = e.target.value;
              updateDraft((c) => ({ ...c, custom_title: val || null }));
            }}
            className="h-7 w-44 rounded-control border border-line bg-ground px-2 text-xs text-fg placeholder:text-fg-muted focus:border-signal focus:outline-none aria-invalid:border-rose-500"
          />

          <Button
            size="sm"
            variant="secondary"
            disabled={!current}
            onClick={() => {
              const done = saveCurrent();
              if (!done) return;
              setSelectedSavedId(done.saved.id);
              const hints = [
                done.taken && `Another tab has saved a scenario "${done.taken}". Both are kept.`,
                keptNames(kept).length > 0 &&
                  `What is kept while the task is ${done.saved.config.task.kind} is not in it: ${keptNames(kept).join(", ")}.`,
              ].filter(Boolean);
              toast({
                title: `Saved "${done.saved.name}" locally`,
                tone: "success",
                ...(hints.length > 0 && { description: hints.join(" ") }),
              });
            }}
            title="Save custom scenario in browser localStorage"
          >
            <Save className="size-3.5" />
            Save
          </Button>

          {savedScenarios.length > 0 && (
            <div className="flex items-center gap-1">
              <select
                aria-label="Load saved custom scenario"
                value={selectedSavedId}
                onChange={(e) => {
                  const id = e.target.value;
                  setSelectedSavedId(id);
                  if (!id) return;
                  dismissEditorError();
                  void openSaved(id);
                }}
                className="h-7 max-w-64 truncate rounded-control border border-line bg-ground px-2 text-xs text-fg focus:border-signal focus:outline-none"
              >
                <option value="">Saved ({savedScenarios.length})…</option>
                {savedScenarios.map((s) => (
                  <option key={s.id} value={s.id}>
                    {s.name}
                    {s.config.id && ` · from ${s.config.id}`}
                  </option>
                ))}
              </select>
              {selectedSavedId && (
                <Button
                  size="sm"
                  variant="ghost"
                  onClick={() => {
                    if (deleteSaved(selectedSavedId)) setSelectedSavedId("");
                  }}
                  title="Delete selected saved scenario"
                >
                  <Trash2 className="size-3.5" />
                </Button>
              )}
            </div>
          )}
        </div>

        <div className="flex flex-wrap items-center gap-1.5">
          <input
            ref={fileInputRef}
            type="file"
            accept=".json,application/json"
            onChange={(e) => void handleImportFile(e)}
            className="hidden"
          />
          <Button size="sm" variant="secondary" onClick={() => fileInputRef.current?.click()}>
            <Upload className="size-3.5" />
            Import
          </Button>
          <Button size="sm" variant="secondary" disabled={!current} onClick={handleExport}>
            <Download className="size-3.5" />
            Export
          </Button>
          <Button size="sm" variant="secondary" disabled={!current} onClick={() => void handleCopyCli()}>
            <Copy className="size-3.5" />
            CLI
          </Button>

          {(draft || entry) && <CheckBadge check={check} partlyRead={!entry && notes.length > 0} />}

          {/* The server decides again on a run, so only a known refusal blocks the button. */}
          <Button
            size="sm"
            disabled={check.state === "invalid" || unread.length > 0 || running || !current}
            onClick={() => current && void runCustomConfig(current)}
          >
            {running ? <RefreshCw className="size-3.5 animate-spin" /> : <Play className="size-3.5" />}
            Run in Studio
          </Button>
        </div>
      </div>

      {saveError && (
        <ErrorCallout title={saveError.title} messages={saveError.messages} className="m-2 shrink-0" />
      )}

      {runError && (
        <ErrorCallout title="The run failed" messages={runError} className="m-2 shrink-0" />
      )}

      <CellNotice className="m-2 shrink-0" />

      {/* Main split workspace */}
      <div className="grid min-h-0 flex-1 grid-cols-1 gap-px bg-line lg:grid-cols-[480px_1fr]">
        {/* Left: Structured sections + Raw JSON */}
        <div className="flex min-h-0 flex-col bg-surface">
          <div className="flex shrink-0 items-center gap-1 border-b border-line px-3 py-2">
            <Tabs
              label="Editor sections"
              idPrefix="editor"
              items={SECTIONS}
              active={activeSection}
              onSelect={setActiveSection}
            />
          </div>

          <div
            role="tabpanel"
            id={`editor-panel-${activeSection}`}
            aria-labelledby={`editor-tab-${activeSection}`}
            className="min-h-0 flex-1 overflow-y-auto p-3"
          >
            {loadError && (
              <ErrorCallout
                title="The scenario could not be loaded"
                messages={loadError.messages}
                className="mb-3"
                actions={
                  <Button size="sm" variant="secondary" onClick={() => void loadPreset(loadError.slug)}>
                    Try again
                  </Button>
                }
              />
            )}
            {(draft || entry) && check.state === "invalid" && (
              <ErrorCallout
                title={
                  unknownFields
                    ? "This scenario has settings that do not exist"
                    : entry
                      ? "This JSON cannot be read as a scenario"
                      : "This configuration cannot run"
                }
                messages={check.messages}
                className="mb-3"
                actions={
                  unknownFields && (
                    <Button size="sm" variant="secondary" onClick={() => void readText(true)}>
                      Open without them
                    </Button>
                  )
                }
              />
            )}
            {unread.length > 0 && (
              <ErrorCallout
                title="An input is not used"
                messages={[`Correct or reset it before a run: ${unread.join(", ")}.`]}
                className="mb-3"
              />
            )}
            {(draft || entry) && check.state === "unavailable" && (
              <ErrorCallout
                tone="warning"
                title="This configuration could not be checked"
                messages={check.messages}
                className="mb-3"
                actions={
                  <Button size="sm" variant="secondary" onClick={() => void (entry ? readText() : requestPreview())}>
                    Check again
                  </Button>
                }
              />
            )}
            {!entry && notes.length > 0 && (
              <ErrorCallout
                tone="warning"
                title="The JSON was not read as written"
                messages={notes}
                className="mb-3"
                actions={
                  <Button size="sm" variant="secondary" onClick={formatRawJson}>
                    Replace the text with what runs
                  </Button>
                }
              />
            )}
            {!entry && changeError && (
              <ErrorCallout title="This choice could not be made" messages={changeError} className="mb-3" />
            )}
            {!entry && keptTexts(kept).length > 0 && (
              <ErrorCallout
                tone="warning"
                title={`Kept while the task is ${draft?.task.kind}`}
                messages={keptTexts(kept)}
                className="mb-3"
              />
            )}
            {!entry && remarks.length > 0 && (
              <ErrorCallout
                tone="warning"
                title="This may not be what you want"
                messages={remarks}
                className="mb-3"
              />
            )}
            {preview && check.state === "valid" && (
              <CellNotesCallout name={preview.cell.id.name} notes={preview.cell_notes} className="mb-3" />
            )}
            {draft && preview && check.state === "valid" && preview.changes.length > 0 && (
              <details className="mb-3 border-l-2 border-amber-500 pl-2 text-xs text-fg">
                <summary className="cursor-pointer focus-visible:outline-2 focus-visible:outline-signal">
                  This is not the scenario {draft.id} as it is.
                </summary>
                <ul className="mt-1 list-disc pl-4">
                  {preview.changes.map((c) => (
                    <li key={c}>{c}</li>
                  ))}
                </ul>
              </details>
            )}
            {activeSection !== "json" && entry ? (
              entry.state === "reading" ? (
                <p className="text-xs text-fg-muted">The server is reading the JSON text…</p>
              ) : (
                <Button size="sm" variant="secondary" onClick={() => setActiveSection("json")}>
                  Open the JSON section
                </Button>
              )
            ) : !draft && !entry ? (
              !loadError && (
                <div className="flex items-center gap-2 text-xs text-fg-muted">
                  <FolderOpen className="size-4" /> Loading configuration…
                </div>
              )
            ) : draft && activeSection === "task" ? (
              <TaskSection draft={draft} update={updateDraft} />
            ) : draft && activeSection === "scene" ? (
              <SceneSection draft={draft} update={updateDraft} />
            ) : draft && activeSection === "sensors" ? (
              <SensorsSection draft={draft} update={updateDraft} />
            ) : draft && activeSection === "control" ? (
              <ControlSection draft={draft} update={updateDraft} />
            ) : draft && activeSection === "all" ? (
              <AllSettingsSection
                source={`${loads} ${cell?.name} ${cell?.content_hash}`}
                draft={draft}
                update={updateDraft}
                reset={resetDraft}
                problems={check.state === "invalid" ? check.problems : NO_PROBLEMS}
                onUnread={setUnread}
              />
            ) : (
              <div className="flex h-full min-h-[380px] flex-col gap-2">
                <div className="flex items-center justify-between">
                  <span className="text-[11px] font-medium text-fg-muted">
                    Full ScenarioConfig JSON (synced live; portable to `vg-cli run --config`)
                  </span>
                  <Button size="sm" variant="secondary" disabled={!current} onClick={formatRawJson}>
                    Format
                  </Button>
                </div>
                <textarea
                  aria-label="ScenarioConfig raw JSON"
                  value={rawJson}
                  onChange={(e) => setRawJson(e.target.value)}
                  spellCheck={false}
                  className="min-h-0 flex-1 resize-none rounded-control border border-line bg-ground p-2.5 font-mono text-[11px] leading-relaxed text-fg focus:border-signal focus:outline-none"
                />
              </div>
            )}
          </div>
        </div>

        {/* Right: Live 3D + t=0 Camera Preview */}
        <div className="flex min-h-0 flex-col bg-ground">
          <div className="flex h-9 shrink-0 items-center justify-between border-b border-line bg-surface px-3 text-xs">
            <span className="font-semibold text-fg">Live t = 0 scene preview</span>
            <div className="flex items-center gap-2">
              {preview?.ik_warning && <Badge tone="warning">{preview.ik_warning}</Badge>}
              {preview && (check.state === "invalid" || check.state === "unavailable") && (
                <Badge tone="warning">Shows the last accepted configuration</Badge>
              )}
              <Button
                size="sm"
                variant="ghost"
                disabled={!current || check.state === "checking"}
                onClick={() => void requestPreview()}
              >
                <RefreshCw className={`size-3.5 ${check.state === "checking" ? "animate-spin" : ""}`} />
                Refresh
              </Button>
            </div>
          </div>

          <div className="relative min-h-0 flex-1 bg-ground">
            {preview ? (
              <EditorPreview3D preview={preview} />
            ) : (
              <div className="grid h-full place-items-center text-xs text-fg-muted">
                {check.state === "checking" && !loadError ? "Rendering scene preview…" : "No scene preview"}
              </div>
            )}
          </div>

          <div className="grid h-56 shrink-0 grid-cols-2 gap-px border-t border-line bg-line">
            <div className="flex min-h-0 flex-col bg-surface p-2">
              <span className="mb-1 font-mono text-[11px] text-fg-muted">
                Eye-in-Hand (t = 0{preview ? `, ${preview.image_width}×${preview.image_height}` : ""})
              </span>
              <div className="relative grid min-h-0 flex-1 place-items-center overflow-hidden rounded-control bg-black">
                {preview?.eih_png_base64 ? (
                  <img
                    src={`data:image/png;base64,${preview.eih_png_base64}`}
                    alt="Initial eye-in-hand camera preview"
                    className="absolute inset-0 size-full object-contain"
                  />
                ) : (
                  <span className="text-[11px] text-fg-muted">
                    {draft && fidelityOf(draft) === "analytical" ? "Tier A (no image rendered)" : "No preview image"}
                  </span>
                )}
              </div>
            </div>

            <div className="flex min-h-0 flex-col bg-surface p-2">
              <span className="mb-1 font-mono text-[11px] text-fg-muted">
                External Camera (t = 0)
              </span>
              <div className="relative grid min-h-0 flex-1 place-items-center overflow-hidden rounded-control bg-black">
                {preview?.ext_png_base64 ? (
                  <img
                    src={`data:image/png;base64,${preview.ext_png_base64}`}
                    alt="Initial external camera preview"
                    className="absolute inset-0 size-full object-contain"
                  />
                ) : (
                  <span className="text-[11px] text-fg-muted">
                    {draft && fidelityOf(draft) === "analytical" ? "Tier A (no image rendered)" : "No preview image"}
                  </span>
                )}
              </div>
            </div>
          </div>
        </div>
      </div>
    </div>
  );
}
