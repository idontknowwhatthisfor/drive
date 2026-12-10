#!/bin/bash
# Scripted handling checks: each run's trace goes to OUT/<name>.txt, and a one-line summary per run
# to OUT/summary.txt (the furthest from the centre line, the share of samples off the asphalt, the
# largest sideslip, the top speed (either way), and the run's last line). Extra arguments go to every
# run (e.g. --no-esc). Runs are repeatable (fixed 1/60 s frames), so two OUT folders can be diffed.
# tests/baseline/: eng.txt is the summary for eng_game's handling (the model now); old.txt was drive's
# own chassis before it was replaced, kept to compare against.
#   tests/physics_checks.sh OUT [drive options...]
#   QUICK=1 tests/physics_checks.sh OUT ...   (30 s autosteer runs instead of 3 min)
set -u
OUT=${1:?usage: physics_checks.sh OUT [drive options]}
shift
EXTRA=("$@")
cd "$(dirname "$0")/.." || exit 1
mkdir -p "$OUT"
: > "$OUT/summary.txt"
AUTO_FRAMES=10800
[ "${QUICK:-0}" = 1 ] && AUTO_FRAMES=1800

run() {  # name, then drive's options
    local name=$1
    shift
    ./drive --no-settings --mute "$@" ${EXTRA[@]+"${EXTRA[@]}"} > "$OUT/$name.txt" 2>&1
    awk -v name="$name" '
        /^t / {
            n++
            for (i = 1; i <= NF; i++) {
                if ($i == "lat") { l = $(i + 1); if (l < 0) l = -l; if (l > lat) lat = l }
                if ($i == "slip") { s = $(i + 1); if (s < 0) s = -s; if (s > slip) slip = s }
                if ($i == "km/h") { k = $(i - 1) + 0; if (k < 0) k = -k; if (k > top) top = k }
            }
            if ($NF != "asphalt" && $(NF - 2) != "asphalt") off++  # (bike lines end in the wheelie)
        }
        /^drive: [0-9]+ frames/ { last = $0 }
        END { printf "%-22s maxlat %5.2f m  off-asphalt %5.1f %%  maxslip %5.1f deg  top %5.1f km/h | %s\n",
                     name, lat, n ? 100 * off / n : 0, slip, top, last }' "$OUT/$name.txt" | tee -a "$OUT/summary.txt"
}

# autosteer, full throttle: stays on the asphalt
for car in rs3 laferrari inline4 ca2006 agera-r mustang-v6 lfa rb26; do
    run "auto-$car" --engine-type "$car" --start --throttle 1 --autosteer --frames $AUTO_FRAMES --trace
done
# parked 10 s with the engine running: does not move
run parked --engine-type rs3 --start --frames 600 --trace
# full lock at a crawl, and reversing at full lock
run crawl-lock --engine-type inline4 --start --throttle 0.15 --steer 1 --frames 900 --trace-period 0.5
run reverse-lock --engine-type inline4 --start --reverse --throttle 0.3 --steer 1 --frames 900 --trace-period 0.5
# 0-100 km/h, with and without traction control
run launch-tc --engine-type laferrari --start --throttle 1 --frames 600 --trace-period 0.1
run launch-notc --engine-type laferrari --start --no-tc --throttle 1 --frames 600 --trace-period 0.1
# power-on slide on half lock without TC, and the same caught by countersteering after 3 s
run powerslide --engine-type laferrari --start --no-tc --throttle 1 --steer 0.5 --frames 600 --trace-period 0.1
run powerslide-catch --engine-type laferrari --start --no-tc --throttle 1 --steer 0.5 --steer-after 3 -0.6 --lift 4 --frames 600 --trace-period 0.1
# lift-off mid-corner at speed
run liftoff --engine-type lfa --start --throttle 1 --steer 0 --steer-after 6 0.4 --lift 6.5 --frames 720 --trace-period 0.1
# bikes: autosteer (eng_game's arcade riding), a launch with the wheelie control on (the front stays
# down), and off (it lifts and, flat out, loops over)
for bike in s1000rr road-glide mxking; do
    run "auto-$bike" --engine-type "$bike" --start --throttle 1 --autosteer --frames $AUTO_FRAMES --trace
done
run bike-launch --engine-type s1000rr --start --throttle 1 --frames 360 --trace-period 0.1
run bike-wheelie --engine-type s1000rr --start --throttle 1 --no-wheelie-control --frames 360 --trace-period 0.1
