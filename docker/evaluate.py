#!/usr/bin/env python3
"""Evaluate the planner runs of docker/run_demo.sh against the paper's numbers.

For every run it reads the planner's own results.log line (COMP_TIME_MS, SOLUTION_QUALITY)
and the densely simulated trajectory path_dense.csv, and checks
  * the goal (and every gate) is reached within d_tol = 0.3 m (Table I),
  * the trajectory is collision free in the ESDF map (nearest-voxel distance > 0),
  * the single-rotor thrusts u_1..u_4 stay within [thrust_min, thrust_max] of drone.yaml.
The mean and best trajectory durations are compared with the paper (Table II / Table IV).
"""
import csv
import os
import sys

import numpy as np
import yaml

# Paper numbers: (Ta mean, Ta std, Tb best, computation time [s]) and the PASS band on mean T
PAPER = {
    "forest0": {"table": "Table II, Forest case 0", "Ta": 1.10, "Ta_std": 0.13, "Tb": 0.96,
                "ct": 14.92, "band": 0.20},
    "racing": {"table": "Table IV, racing with obstacles", "Ta": 7.10, "Ta_std": 0.06,
               "Tb": 7.01, "ct": 734.65, "band": 0.10},
}
D_TOL = 0.3


def load_results(path):
    rows = []
    if not os.path.isfile(path):
        return rows
    with open(path) as f:
        for line in f:
            fields = {}
            for item in line.strip().split(";"):
                if ":" in item:
                    key, value = item.split(":", 1)
                    fields[key] = value
            if fields:
                rows.append(fields)
    return rows


def load_esdf(path):
    with open(path, "rb") as f:
        voxels = np.load(f)
        centroid = np.load(f)
        extents = np.load(f)
    return voxels, centroid, float(np.max(extents))


def esdf_lookup(esdf, points):
    voxels, centroid, max_extent = esdf
    res = voxels.shape[0]
    dp = max_extent / (res - 1.0)
    min_ext = centroid - max_extent / 2.0
    idx = np.clip(np.rint((points - min_ext) / dp).astype(int), 0, res - 1)
    return voxels[idx[:, 0], idx[:, 1], idx[:, 2]]


def load_path(path):
    with open(path) as f:
        reader = csv.DictReader(f)
        rows = list(reader)
    def col(name):
        return np.array([float(r[name]) for r in rows])
    pos = np.stack([col("p_x"), col("p_y"), col("p_z")], axis=1)
    thrusts = np.stack([col("u_%d" % i) for i in range(1, 5)], axis=1)
    return col("t"), pos, thrusts


def main():
    out_dir, scenario = sys.argv[1], sys.argv[2]
    ref = PAPER[scenario]
    cfg = yaml.safe_load(open(os.path.join(out_dir, "sst.yaml")))
    drone = yaml.safe_load(open(os.path.join(out_dir, "drone.yaml")))
    esdf = load_esdf(os.path.join(out_dir, cfg["map"]))
    goal = np.array(cfg["end"]["position"], dtype=float)
    gates = [np.array(g, dtype=float) for g in (cfg.get("gates") or [])]
    tmin, tmax = float(drone["thrust_min"]), float(drone["thrust_max"])

    results = load_results(os.path.join(out_dir, "results.log"))
    durations = []
    ok_all = True
    print("[demo] run  T[s]   comp[s]  iters     goal_err[m]  max_gate_err[m]  min_esdf[m]  "
          "thrust[N] min/max  ok")
    run_dirs = sorted(d for d in os.listdir(out_dir) if d.startswith("run_"))
    by_name = {r.get("NAME"): r for r in results}
    for run_dir in run_dirs:
        res = by_name.get("%s_run%s" % (scenario, run_dir[4:]), {})
        path_file = os.path.join(out_dir, run_dir, "path_dense.csv")
        quality = float(res.get("SOLUTION_QUALITY", "-1"))
        if quality <= 0 or not os.path.isfile(path_file):
            print("[demo] %s: no solution (no results.log line or no path_dense.csv)" % run_dir)
            ok_all = False
            continue
        t, pos, thrusts = load_path(path_file)
        goal_err = float(np.linalg.norm(pos[-1] - goal))
        gate_err = max([float(np.min(np.linalg.norm(pos - g, axis=1))) for g in gates] or [0.0])
        min_esdf = float(np.min(esdf_lookup(esdf, pos)))
        ok = (goal_err <= D_TOL and gate_err <= D_TOL and min_esdf > 0.0
              and thrusts.min() >= tmin - 1e-6 and thrusts.max() <= tmax + 1e-6)
        ok_all &= ok
        durations.append(quality)
        print("[demo] %-4s %6.3f %8.2f %9s %8.3f %12.3f %16.3f %10.2f/%.2f  %s" % (
            run_dir[4:], quality, float(res["COMP_TIME_MS"]) / 1000.0, res.get("NUM_ITERS", "-"),
            goal_err, gate_err, min_esdf, thrusts.min(), thrusts.max(), "yes" if ok else "NO"))
        print("[demo]      dense trajectory end time %.3f s, %d samples" % (t[-1], len(t)))

    if durations:
        mean_t, std_t, best_t = np.mean(durations), np.std(durations), np.min(durations)
        lo, hi = ref["Ta"] * (1 - ref["band"]), ref["Ta"] * (1 + ref["band"])
        print("[demo] ours : Ta = %.3f +- %.3f s, Tb = %.3f s over %d runs" % (
            mean_t, std_t, best_t, len(durations)))
        print("[demo] paper: Ta = %.2f +- %.2f s, Tb = %.2f s, comp. time %.2f s (%s)" % (
            ref["Ta"], ref["Ta_std"], ref["Tb"], ref["ct"], ref["table"]))
        in_band = lo <= mean_t <= hi
        print("[demo] mean T within +-%d%% of paper Ta [%.3f, %.3f]: %s" % (
            round(ref["band"] * 100), lo, hi, in_band))
        ok_all &= in_band
    else:
        ok_all = False
    print("[demo] RESULT: %s" % ("PASS" if ok_all else "FAIL"))
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
