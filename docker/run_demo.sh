#!/bin/bash
# Headless demo: runs the sampling-based minimum-time planner RUNS times on one scenario of the
# paper and evaluates the found trajectories (docker/evaluate.py prints the [demo] RESULT line).
set -euo pipefail

REPO=/opt/sb_planner
SCENARIO="${SCENARIO:-forest0}"
RUNS="${RUNS:-3}"
MAX_ITERS_WO_IMPR="${MAX_ITERS_WO_IMPR:-200000}"
OUT_DIR="${OUT_DIR:-$(mktemp -d)}"
TIME_LIMIT="${TIME_LIMIT:-0}"   # seconds per run; 0 = no limit. On SIGINT the planner stops and keeps its best trajectory

mkdir -p "$OUT_DIR"
cd "$OUT_DIR"
ln -sfn "$REPO/blender" blender
cp "$REPO/drone.yaml" drone.yaml
python3 "$REPO/docker/make_config.py" "$REPO/sst.yaml" "$SCENARIO" sst.yaml
rm -f results.log

echo "[demo] scenario=$SCENARIO runs=$RUNS max_num_iterations_wo_impr=$MAX_ITERS_WO_IMPR time_limit=$TIME_LIMIT out=$OUT_DIR"
for i in $(seq 1 "$RUNS"); do
    run_dir="$OUT_DIR/run_$i"
    mkdir -p "$run_dir"
    echo "[demo] run $i/$RUNS started $(date -u +%H:%M:%S)"
    limit=()
    if [ "$TIME_LIMIT" != "0" ]; then limit=(timeout -s INT "$TIME_LIMIT"); fi
    "${limit[@]}" "$REPO/main" --name "${SCENARIO}_run$i" --logfile "$OUT_DIR/results.log" \
        --output_folder "$run_dir/" --max_num_iterations_wo_impor "$MAX_ITERS_WO_IMPR" \
        > "$run_dir/planner.log" 2>&1 && status=0 || status=$?
    # main() returns 1 after a normal run (src/main.cpp); anything else is reported
    if [ "$status" -ne 1 ]; then
        echo "[demo] run $i: planner exit status $status; last lines of its log:"
        tail -n 3 "$run_dir/planner.log" | cut -c1-200 | sed 's/^/    /'
    fi
    grep -E "iterate ended with time|total_calc_time_ms|loop ended|signal_received during" "$run_dir/planner.log" | sed 's/^/    /' || true
    sleep 1   # the planner seeds its RNG with time(NULL): keep runs on different seconds
done

python3 "$REPO/docker/evaluate.py" "$OUT_DIR" "$SCENARIO"
