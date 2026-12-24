import { Component, type ComponentProps } from "react";
import { SceneCanvas } from "@vitavision/three-react";
import { ErrorCallout } from "./ErrorCallout";

type Props = ComponentProps<typeof SceneCanvas>;

const NO_WEBGL =
  "This browser cannot draw with WebGL, which happens on remote desktops, in virtual machines and with a blocked graphics driver. The camera images, the plots and the Editor work without it.";

let available: boolean | undefined;

/** Whether this browser can draw 3D. Asked once: a browser allows only a few contexts. */
function canDraw3D(): boolean {
  if (available === undefined) {
    const gl = document.createElement("canvas").getContext("webgl2");
    available = gl != null;
    gl?.getExtension("WEBGL_lose_context")?.loseContext();
  }
  return available;
}

/**
 * `SceneCanvas`, or a message in its place when it cannot be drawn. WebGL is often missing on
 * remote desktops and virtual machines, and nothing else in the Studio needs it.
 */
export class Scene3D extends Component<Props, { failure: string | null }> {
  override state = { failure: canDraw3D() ? null : NO_WEBGL };

  static getDerivedStateFromError(error: unknown) {
    const reason = error instanceof Error ? error.message : String(error);
    return { failure: `This is a defect in the Studio (${reason}). The camera images, the plots and the Editor work without it.` };
  }

  override render() {
    if (this.state.failure === null) return <SceneCanvas {...this.props} />;
    return (
      <div className="p-3">
        <ErrorCallout
          title="The 3D view cannot be shown"
          messages={[this.state.failure]}
        />
      </div>
    );
  }
}
