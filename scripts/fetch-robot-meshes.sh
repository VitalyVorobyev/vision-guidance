#!/usr/bin/env bash
# Provision the UR5e link meshes for the Guidance Studio's 3D view.
#
# The meshes (per-link GLB, link frame, +Z up, metres; BSD-3-Clause, converted from
# Universal Robots' ROS 2 description) are NOT committed here. They are produced by the
# sibling project `etendue` (`tools/robot-assets/build.py`, pinned upstream commits) and
# copied from its checkout into the git-ignored `assets/robots/ur5e/meshes/`.
#
# Usage:
#   scripts/fetch-robot-meshes.sh [--force] [ETENDUE_DIR]
#
# ETENDUE_DIR (argument or environment variable) defaults to `../etendue` next to this
# repository. Order of attempts:
#   1. copy from an etendue checkout that already has the built meshes;
#   2. otherwise run etendue's own build there (needs `uv`), then copy.
# Without the meshes the Studio still works: it draws the arm from primitives.
set -euo pipefail

ROBOT="ur5e"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEST_ROBOT="$REPO_ROOT/assets/robots/$ROBOT"
MANIFEST="$DEST_ROBOT/robot.json"

FORCE=0
ETENDUE_ARG=""
for arg in "$@"; do
  case "$arg" in
    --force) FORCE=1 ;;
    -h|--help) sed -n '2,17p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0 ;;
    -*) echo "error: unknown option '$arg'" >&2; exit 2 ;;
    *) ETENDUE_ARG="$arg" ;;
  esac
done
ETENDUE="${ETENDUE_ARG:-${ETENDUE_DIR:-$REPO_ROOT/../etendue}}"

[ -f "$MANIFEST" ] || { echo "error: $MANIFEST not found" >&2; exit 1; }

# Mesh paths named by the manifest's `visuals` (relative to the manifest).
MESHES=()
while IFS= read -r line; do
  MESHES+=("$line")
done < <(grep -o '"mesh"[[:space:]]*:[[:space:]]*"[^"]*"' "$MANIFEST" | sed 's/.*"\([^"]*\)"$/\1/')
[ "${#MESHES[@]}" -gt 0 ] || { echo "error: no visuals listed in $MANIFEST" >&2; exit 1; }

# Print the meshes of the manifest that are missing (or empty) under robot directory $1.
missing_in() {
  local m
  for m in "${MESHES[@]}"; do
    [ -s "$1/$m" ] || echo "$m"
  done
}

summary() {
  local m total=0 size
  echo "UR5e meshes in $DEST_ROBOT:"
  for m in "${MESHES[@]}"; do
    if [ -s "$DEST_ROBOT/$m" ]; then
      size=$(wc -c < "$DEST_ROBOT/$m" | tr -d ' ')
      total=$((total + size))
      printf '  ok       %-34s %9d bytes\n' "$m" "$size"
    else
      printf '  MISSING  %s\n' "$m"
    fi
  done
  echo "  total $((total / 1024)) KiB in ${#MESHES[@]} files"
}

if [ "$FORCE" -eq 0 ] && [ -z "$(missing_in "$DEST_ROBOT")" ]; then
  summary
  echo "OK: all ${#MESHES[@]} meshes already present (use --force to copy again)."
  exit 0
fi

if [ ! -d "$ETENDUE" ]; then
  echo "FAILED: no etendue checkout at '$ETENDUE'." >&2
  echo "  Clone etendue next to this repository, or pass its path:" >&2
  echo "    scripts/fetch-robot-meshes.sh /path/to/etendue   (or ETENDUE_DIR=/path/to/etendue)" >&2
  exit 1
fi
ETENDUE="$(cd "$ETENDUE" && pwd)"
SRC_ROBOT="$ETENDUE/assets/robots/$ROBOT"

if [ -n "$(missing_in "$SRC_ROBOT")" ]; then
  BUILD="$ETENDUE/tools/robot-assets/build.py"
  echo "etendue at $ETENDUE has no built $ROBOT meshes; running its build ..."
  if [ ! -f "$BUILD" ]; then
    echo "FAILED: $BUILD not found (is '$ETENDUE' an etendue checkout?)." >&2
    exit 1
  fi
  if ! command -v uv >/dev/null 2>&1; then
    echo "FAILED: 'uv' is required to build the meshes (https://docs.astral.sh/uv/)." >&2
    echo "  Or build them in etendue yourself:" >&2
    echo "    (cd $ETENDUE && uv run --locked --project tools/robot-assets tools/robot-assets/build.py --robot $ROBOT)" >&2
    exit 1
  fi
  (cd "$ETENDUE" && uv run --locked --project tools/robot-assets tools/robot-assets/build.py --robot "$ROBOT")
  STILL="$(missing_in "$SRC_ROBOT")"
  if [ -n "$STILL" ]; then
    echo "FAILED: etendue's build did not produce:" >&2
    echo "$STILL" | sed 's/^/  /' >&2
    exit 1
  fi
fi

# The meshes are in link frames: they only fit a kinematic model built from the same URDF.
for f in robot.urdf robot.json; do
  if ! cmp -s "$SRC_ROBOT/$f" "$DEST_ROBOT/$f"; then
    echo "warning: $f differs between etendue and this repository; the meshes may not match" >&2
    echo "         the kinematic model used here. Check the link poses in the Studio." >&2
  fi
done

for m in "${MESHES[@]}"; do
  mkdir -p "$(dirname "$DEST_ROBOT/$m")"
  cp "$SRC_ROBOT/$m" "$DEST_ROBOT/$m"
done

summary
LEFT="$(missing_in "$DEST_ROBOT")"
if [ -n "$LEFT" ]; then
  echo "FAILED: $(echo "$LEFT" | wc -l | tr -d ' ') of ${#MESHES[@]} meshes are missing." >&2
  exit 1
fi
echo "OK: copied ${#MESHES[@]} meshes from $SRC_ROBOT (licence: $DEST_ROBOT/LICENSE, BSD-3-Clause)."
