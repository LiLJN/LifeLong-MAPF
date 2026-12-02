#!/usr/bin/env python3
"""Compare planners on one map over several seeds.

For every planner and seed it runs the simulator (each run is kept in
output/compare_<map>/<planner>_seed<S>/, so any run can be visualized), then
reports, per planner, the mean over seeds of:

  all goals at      the step at which the last of the robots' goals is reached
                    (16 robots x 10 goals = the 160th goal)
  sum of finishes   each robot's step at its last goal, added over all robots
                    (the "sum of costs": total robot-steps until every robot is done)
  moves             total cells moved by all robots (the whole run)
  planning time     wall-clock time spent inside the planner: total per run,
                    average per step, and the slowest single step

plus goals reached, robots that died and stall warnings. Results are written to
results.csv (one row per run) and summary.md in the same folder.

    python3 scripts/compare_planners.py                         # scattered map, 16 robots x 10 goals, seeds 1-10
    python3 scripts/compare_planners.py --seeds 1-20 --planners pibt pibt-noswap lacam
    python3 scripts/compare_planners.py --map examples/structured_warehouse.txt --goals 8
    python3 scripts/compare_planners.py --extra "--battery 60"  # any other simulator options
"""

import argparse
import csv
import os
import re
import shlex
import statistics
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BIN = os.path.join(ROOT, "build", "warehouse_mapf")


def parse_seeds(text):
    seeds = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            seeds += list(range(int(a), int(b) + 1))
        else:
            seeds.append(int(part))
    return seeds


def planner_args(name):
    """'pibt', 'lacam', 'cbs', 'ecbs', or pibt/lacam plus '-noswap' (swap rule off)."""
    base, _, variant = name.partition("-")
    if base not in ("pibt", "lacam", "cbs", "ecbs") or variant not in ("", "noswap"):
        sys.exit(f"unknown planner '{name}' (use pibt, lacam, cbs, ecbs, pibt-noswap, lacam-noswap)")
    return ["--planner", base] + (["--no-swap"] if variant else [])


def goal_times(traj_path, goals_per_robot):
    """Step at which each robot reached its last goal (None if it never did)."""
    finish = {}
    with open(traj_path) as f:
        for r in csv.DictReader(f):
            rid = int(r["robot"])
            if rid not in finish:
                finish[rid] = None
            if finish[rid] is None and int(r["tasks_done"]) >= goals_per_robot:
                finish[rid] = int(r["t"])
    return finish


def report_value(log, label, cast=float):
    m = re.search(rf"^{re.escape(label)}\s*:\s*([-\d.]+)", log, re.M)
    return cast(m.group(1)) if m else None


def run_one(args, planner, seed, out_dir):
    cmd = [BIN, "--map", args.map, "--robots", str(args.robots), "--goals", str(args.goals),
           "--seed", str(seed), "--quiet", "--out", out_dir] + planner_args(planner) + shlex.split(args.extra)
    t0 = time.perf_counter()
    proc = subprocess.run(cmd, capture_output=True, text=True)
    wall = time.perf_counter() - t0
    log = proc.stdout + proc.stderr
    with open(os.path.join(out_dir, "log.txt"), "w") as f:
        f.write(log)
    if proc.returncode not in (0, 2):
        sys.exit(f"{planner} seed {seed} failed:\n{log[-800:]}")

    finish = goal_times(os.path.join(out_dir, "trajectory.csv"), args.goals)
    done = [t for t in finish.values() if t is not None]
    all_done = len(done) == len(finish)
    pm = re.search(r"planning time\s*:\s*([\d.]+) ms total, ([\d.]+) ms avg / ([\d.]+) ms max", log)
    gm = re.search(r"goals reached\s*:\s*(\d+) / (\d+)", log)
    return {
        "planner": planner, "seed": seed,
        "goals_reached": int(gm.group(1)), "goals_total": int(gm.group(2)),
        "all_goals_step": max(done) if all_done else "",
        "sum_of_finish_steps": sum(done) if all_done else "",
        "moves": report_value(log, "total moves", int),
        "deaths": report_value(log, "robots died", int) or 0,
        "stalls": report_value(log, "stall warnings", int),
        "plan_ms_total": float(pm.group(1)), "plan_ms_avg_step": float(pm.group(2)),
        "plan_ms_max_step": float(pm.group(3)),
        "run_seconds": round(wall, 3),
    }


def mean(rows, key):
    vals = [r[key] for r in rows if r[key] != ""]
    return statistics.mean(vals) if vals else None


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--map", default=os.path.join(ROOT, "examples", "scattered_map.txt"))
    p.add_argument("--robots", type=int, default=16)
    p.add_argument("--goals", type=int, default=10, help="goals per robot (default 10)")
    p.add_argument("--seeds", default="1-10", help="e.g. 1-10 or 1,4,7 (default 1-10)")
    p.add_argument("--planners", nargs="+", default=["pibt", "pibt-noswap", "lacam", "cbs"],
                   help="any of pibt, lacam, cbs, ecbs, pibt-noswap, lacam-noswap")
    p.add_argument("--extra", default="", help="other simulator options, in quotes")
    args = p.parse_args()
    args.map = os.path.abspath(args.map)
    if not os.path.exists(BIN):
        sys.exit("build first: cmake -S . -B build && cmake --build build")

    stem = os.path.basename(args.map).replace(".txt", "").replace("_map", "")
    base = os.path.join(ROOT, "output", f"compare_{stem}")
    os.makedirs(base, exist_ok=True)
    seeds = parse_seeds(args.seeds)

    rows = []
    for planner in args.planners:
        for seed in seeds:
            out_dir = os.path.join(base, f"{planner}_seed{seed}")
            os.makedirs(out_dir, exist_ok=True)
            r = run_one(args, planner, seed, out_dir)
            rows.append(r)
            print(f"{planner:6s} seed {seed:3d}: goals {r['goals_reached']}/{r['goals_total']}, "
                  f"all goals at step {r['all_goals_step'] or '-'}, planning {r['plan_ms_total']:.0f} ms")

    with open(os.path.join(base, "results.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    total_goals = args.robots * args.goals
    lines = [f"# {stem}: {args.robots} robots x {args.goals} goals ({total_goals} goals), "
             f"seeds {args.seeds}" + (f", {args.extra}" if args.extra else ""), "",
             "Means over seeds. 'All goals at' and 'sum of finishes' only count runs where every goal was reached.", "",
             "| planner | runs with all goals | all goals at (step) | sum of finishes (robot-steps) | moves "
             "| planning total (ms) | per step (ms) | slowest step (ms) | deaths | stalls |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for planner in args.planners:
        rs = [r for r in rows if r["planner"] == planner]
        ok = sum(r["all_goals_step"] != "" for r in rs)
        fmt = lambda v, d=0: "-" if v is None else f"{v:.{d}f}"
        lines.append(
            f"| {planner} | {ok}/{len(rs)} | {fmt(mean(rs, 'all_goals_step'), 1)} | "
            f"{fmt(mean(rs, 'sum_of_finish_steps'), 0)} | {fmt(mean(rs, 'moves'), 0)} | "
            f"{fmt(mean(rs, 'plan_ms_total'), 1)} | {fmt(mean(rs, 'plan_ms_avg_step'), 3)} | "
            f"{fmt(max(r['plan_ms_max_step'] for r in rs), 3)} | {sum(r['deaths'] for r in rs)} | "
            f"{sum(r['stalls'] or 0 for r in rs)} |")
    summary = "\n".join(lines) + "\n"
    with open(os.path.join(base, "summary.md"), "w") as f:
        f.write(summary)
    print()
    print(summary)
    print(f"per-run results: {os.path.relpath(os.path.join(base, 'results.csv'), ROOT)}; "
          f"runs kept in {os.path.relpath(base, ROOT)}/<planner>_seed<S>/")


if __name__ == "__main__":
    main()
