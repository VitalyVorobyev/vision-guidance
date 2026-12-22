#!/usr/bin/env bash
# Download the full real-robot datasets of the tier R evaluation (ADR 0019) into runs/real/.
#
#   scripts/fetch-real-datasets.sh [ds8] [kuka_1]      (default: both)
#   cargo run --release -p vg-cli -- real-eval runs/real/ds8 runs/real/kuka_1
#
# Every image is checked against the SHA-256 list calibration-rs publishes for it. runs/ is not
# committed; kuka_1 states no licence and must not be redistributed. Needs curl, unzip, uv.
set -euo pipefail

CALIBRATION_RS=cac728bffb0a8d06ae94a79cab9ef14beb9a4cb3
RAW=https://raw.githubusercontent.com/VitalyVorobyev/calibration-rs/$CALIBRATION_RS/regression
DS8_ZIP=https://ndownloader.figshare.com/files/44531219
KUKA_1=https://raw.githubusercontent.com/ihtishamaliktk/RWHE-Calib/610a412fdfe32850cc619359f121a2b063563a3e/Datasets/kuka_1

root=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

get() { curl -fsSL --retry 3 -o "$2" "$1"; }

if command -v sha256sum >/dev/null; then check() { sha256sum -c --quiet "$1"; }
else check() { shasum -a 256 -c --quiet "$1"; }; fi

for name in "${@:-ds8 kuka_1}"; do
  for set in $name; do
    dir=$work/$set
    mkdir -p "$dir/raw"
    get "$RAW/fetch/$set.sha256" "$dir/sums"
    get "$RAW/observations/$set.json" "$dir/observations.json"
    get "$RAW/results/$set/calibration-rs.json" "$dir/calibration.json"
    case $set in
      ds8)
        get "$DS8_ZIP" "$dir/ds8.zip"
        unzip -q "$dir/ds8.zip" -d "$dir/raw"
        images=$dir/raw/DS8/images
        (cd "$dir/raw/DS8" && check "$dir/sums") ;;
      kuka_1)
        while read -r _ file; do
          case $file in *.png) get "$KUKA_1/$file" "$dir/raw/$file" ;; esac
        done <"$dir/sums"
        grep '\.png$' "$dir/sums" >"$dir/image-sums"
        images=$dir/raw
        (cd "$dir/raw" && check "$dir/image-sums") ;;
      *) echo "unknown dataset $set" >&2; exit 1 ;;
    esac
    uv run --no-project --with pillow==11.3.0 --with numpy python -I \
      "$root/scripts/prepare_real_dataset.py" "$set" --images "$images" \
      --observations "$dir/observations.json" --calibration "$dir/calibration.json" \
      --out "$root/runs/real/$set"
  done
done
