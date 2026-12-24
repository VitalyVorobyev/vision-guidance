import { useGuidanceStore } from "../store/useGuidanceStore";

const PROJECT = "https://github.com/VitalyVorobyev/vision-guidance";

/** What to watch in each run. The numbers are those of the recorded runs. */
const WATCH: Record<string, string> = {
  g7_occlusion_reacquire:
    "The part rides on a conveyor, turns and wobbles, and the camera on the wrist follows it. After 4 seconds something covers most of the view. The robot goes on for a moment with its prediction, then waits, and catches up when it sees the part again. The cyan outline is where it believes the part to be.",
  e4_eye_in_hand_contour_follow:
    "A ceiling camera looks once at a part it has never seen, then the camera on the wrist follows its edge. After 2 seconds the part jumps by several millimetres. The robot is back on the edge within half a second.",
  g1_pose_reach_nominal:
    "The camera starts 64 mm away from its goal and turned by 14°. It measures the part in every image and drives to the goal pose above it. At the end it is off by 0.02 mm.",
  e5_tilted_plane_laser:
    "A laser line falls across the seam, and the kink of the line in the image shows where the seam is. The robot follows it and keeps the tool upright on the panel, whose tilt it was not told.",
  g8_static_guide:
    "A ceiling camera measures the part and guides the tool to a point 40 mm above it. The arm covers a part of the view on the way, and the robot knows which edges it hides itself. The cyan outline is where it believes the part to be.",
};

/** The header of the hosted demo: which recorded run is on screen, and what it is about. */
export function DemoBar() {
  const scenarios = useGuidanceStore((s) => s.scenarios);
  const active = useGuidanceStore((s) => s.activeScenario);
  const select = useGuidanceStore((s) => s.selectScenario);
  const loading = useGuidanceStore((s) => s.running);
  return (
    <header className="flex flex-col gap-1.5 border-b border-line bg-surface px-3 py-2">
      <div className="flex flex-wrap items-center gap-x-3 gap-y-1.5">
        <h1 className="text-sm font-semibold text-fg">Robot guidance by cameras</h1>
        <span className="text-xs text-fg-muted">Recorded simulations. No real robot, and nothing is computed here.</span>
        <a className="ml-auto text-xs font-medium text-signal underline" href={PROJECT}>
          Run your own on GitHub
        </a>
      </div>
      <nav aria-label="Recorded runs" className="flex gap-1.5 overflow-x-auto">
        {scenarios.map((s) => (
          <button
            key={s.slug}
            type="button"
            aria-pressed={s.slug === active}
            onClick={() => select(s.slug)}
            className={`shrink-0 rounded-control border px-2.5 py-1 text-xs font-medium focus-visible:outline-2 focus-visible:outline-signal ${
              s.slug === active ? "border-signal bg-signal text-white" : "border-line text-fg hover:bg-fg/5"
            }`}
          >
            {s.title}
          </button>
        ))}
      </nav>
      <p className="max-w-[130ch] text-[13px] leading-snug text-fg">
        {loading && (
          <strong role="status" className="mr-1.5 font-semibold text-signal">
            Loading the run…
          </strong>
        )}
        {WATCH[active]}
      </p>
    </header>
  );
}
