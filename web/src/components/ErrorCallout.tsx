import type { ReactNode } from "react";
import { Copy } from "lucide-react";
import { Button, Callout, toast } from "@vitavision/ui";
import { errorMessages } from "../lib/apiError";

/** The indented lines of a message are settings to paste, so they stand in a block of their own. */
export function Message({ text }: { text: string }) {
  if (!text.includes("\n")) return <span className="wrap-anywhere">{text}</span>;
  const parts: { isSettings: boolean; lines: string[] }[] = [];
  for (const line of text.split("\n")) {
    const isSettings = line.startsWith("  ");
    const last = parts[parts.length - 1];
    if (last?.isSettings === isSettings) last.lines.push(line.trim());
    else parts.push({ isSettings, lines: [line.trim()] });
  }
  return (
    <div className="flex flex-col gap-1.5">
      {parts.map(({ isSettings, lines }, i) =>
        isSettings ? (
          <ul key={i} className="flex flex-col gap-1 border-l border-line pl-2 font-mono text-[11px] text-fg wrap-anywhere">
            {lines.map((line) => (
              <li key={line}>{line}</li>
            ))}
          </ul>
        ) : (
          <p key={i} className="wrap-anywhere">
            {lines.join(" ")}
          </p>
        ),
      )}
    </div>
  );
}

async function copy(text: string): Promise<void> {
  try {
    await navigator.clipboard.writeText(text);
    toast({ title: "The message is copied", tone: "info" });
  } catch (err) {
    toast({ title: "The message was not copied", description: errorMessages(err).join(" "), tone: "error" });
  }
}

const hasSettings = (messages: readonly string[]) => messages.some((m) => m.includes("\n"));

/** Nothing for messages without settings to paste. */
export function CopyMessages({ messages }: { messages: readonly string[] }) {
  if (!hasSettings(messages)) return null;
  return (
    <Button size="sm" variant="secondary" onClick={() => void copy(messages.join("\n\n"))}>
      <Copy className="size-3.5" />
      Copy the message
    </Button>
  );
}

/** A failure with its messages, one per line when there are several. One with settings to paste can be copied. */
export function ErrorCallout({
  title,
  messages,
  tone = "error",
  actions,
  className,
}: {
  title: string;
  messages: readonly string[];
  /** `warning` when nothing failed but something could not be done. */
  tone?: "error" | "warning";
  actions?: ReactNode;
  className?: string | undefined;
}) {
  return (
    <Callout
      tone={tone}
      title={title}
      actions={
        hasSettings(messages) ? (
          <>
            {actions}
            <CopyMessages messages={messages} />
          </>
        ) : (
          actions
        )
      }
      className={className}
    >
      {messages.length === 1 ? (
        <Message text={messages[0]!} />
      ) : (
        <ul className="list-disc pl-4">
          {messages.map((m, i) => (
            <li key={i}>
              <Message text={m} />
            </li>
          ))}
        </ul>
      )}
    </Callout>
  );
}
