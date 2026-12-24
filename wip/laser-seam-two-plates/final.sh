# The last test: 4,724 runs, once. Start: WORK/seam/../ourslot.sh bash WORK/seam/final.sh
[ -e WORK/seam/fin/started ] && { echo "was started already: $(cat WORK/seam/fin/started)"; exit 1; }
mkdir -p WORK/seam/fin; date > WORK/seam/fin/started; cd REPO || exit 1
for b in before after; do
  python3 REPO/scripts/seam_scenes.py run WORK/seam/fin/${b}_ur.json --bin WORK/seam/vg-fin-$b --base-seed 90000 --seeds 30 --jobs 4 || echo "FAILED $b ur"
  python3 REPO/scripts/seam_scenes.py run WORK/seam/fin/${b}_abb.json --bin WORK/seam/vg-fin-$b --cell REPO/assets/cells/irb1200-bench.json --base-seed 90000 --seeds 30 --jobs 4 || echo "FAILED $b abb"
done
python3 WORK/seam/fin_sum.py; echo end
