import { Component, type ReactNode } from "react";
import { Button } from "@vitavision/ui";
import { useEditorStore } from "../store/useEditorStore";
import { ErrorCallout } from "./ErrorCallout";

interface State {
  message: string | null;
}

/**
 * Keeps a rendering defect inside the Editor: the rest of the Studio stays up, and the
 * configuration is still there as JSON.
 */
export class EditorBoundary extends Component<{ children: ReactNode }, State> {
  override state: State = { message: null };

  static getDerivedStateFromError(error: unknown): State {
    return { message: error instanceof Error ? error.message : String(error) };
  }

  private readonly openJson = () => {
    useEditorStore.getState().setActiveSection("json");
    this.setState({ message: null });
  };

  private readonly reload = async () => {
    const { draft, loadPreset } = useEditorStore.getState();
    if (draft) await loadPreset(draft.id);
    this.setState({ message: null });
  };

  override render() {
    if (this.state.message === null) return this.props.children;
    return (
      <div className="p-3">
        <ErrorCallout
          title="The Editor cannot show this configuration"
          messages={[
            `This is a defect in the Studio (${this.state.message}). Your configuration is kept in the JSON section.`,
          ]}
          actions={
            <>
              <Button size="sm" variant="secondary" onClick={this.openJson}>
                Open the JSON section
              </Button>
              <Button size="sm" variant="secondary" onClick={() => void this.reload()}>
                Load the preset again
              </Button>
            </>
          }
        />
      </div>
    );
  }
}
