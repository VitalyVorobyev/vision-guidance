import type { ReactNode } from "react";
import { Callout } from "@vitavision/ui";

/** A failure with its messages, one per line when there are several. */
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
    <Callout tone={tone} title={title} actions={actions} className={className}>
      {messages.length === 1 ? (
        <span className="break-words">{messages[0]}</span>
      ) : (
        <ul className="list-disc pl-4 break-words">
          {messages.map((m, i) => (
            <li key={i}>{m}</li>
          ))}
        </ul>
      )}
    </Callout>
  );
}
