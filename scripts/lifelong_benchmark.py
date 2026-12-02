#!/usr/bin/env python3
"""Lifelong benchmark: goals completed in a fixed number of steps, for several
fleet sizes and planners.

Every run uses --spawn random --lifelong: robots start on random free cells and
get endless random tasks. For a given seed, every planner gets the same start
cells and the same task stream per robot, so the planners face the same
instance. The number of chargers stays what the map has (16 on scattered_map),
so with more robots than chargers, robots queue to charge.

Per (robots, planner) it reports the mean over seeds (± standard deviation) of:
  goals completed   in --steps steps (the throughput measure)
  deaths            robots that ran out of battery
  stalls            stall warnings (a robot made no progress for 40 steps)
  planning time     wall-clock time inside the planner: total per run, per step,
                    and the slowest single step

Output in output/lifelong_<map>/: results.csv (one row per run), summary.md, and
goals.png / planning_time.png (the two curves against fleet size).

    python3 scripts/lifelong_benchmark.py                                  # scattered map, 10..50 robots, seeds 1-5
    python3 scripts/lifelong_benchmark.py --seeds 1-10 --workers 4
    python3 scripts/lifelong_benchmark.py --map examples/structured_warehouse.txt
    python3 scripts/lifelong_benchmark.py --planners pibt pibt-noswap lacam --robots 30 40 50
    python3 scripts/lifelong_benchmark.py --keep                           # keep trajectories, to visualize runs
    python3 scripts/lifelong_benchmark.py --random-battery --tag random_battery
    python3 scripts/lifelong_benchmark.py --extra="--battery 60" --tag battery60
    python3 scripts/lifelong_benchmark.py --map "examples/big_warehouse_r{robots}.txt" --robots 100 200 300
                     # {robots} in --map: a different map per fleet size (make_big_warehouse.py --robots ...)

Runs go in parallel (--workers, default 4). Planning times are wall-clock, so
keep --workers at or below the number of performance cores for fair timing.
"""

import argparse
import concurrent.futures as cf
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
LABEL = {"pibt": "PIBT (swap)", "pibt-noswap": "PIBT (no swap)", "lacam": "LaCAM + PIBT",
         "lacam-noswap": "LaCAM (no swap)", "cbs": "CBS", "ecbs": "ECBS (w = 1.2)"}


def parse_seeds(text):
    out = []
    for part in text.split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b or a) + 1))
    return out


def planner_args(name):
    base, _, variant = name.partition("-")
    if base not in ("pibt", "lacam", "cbs", "ecbs") or variant not in ("", "noswap"):
        sys.exit(f"unknown planner '{name}' (use pibt, lacam, cbs, ecbs, pibt-noswap, lacam-noswap)")
    return ["--planner", base] + (["--no-swap"] if variant else [])


def run_one(job):
    args, planner, robots, seed, out_dir = job
    cmd = [BIN, "--map", args.map.replace("{robots}", str(robots)), "--robots", str(robots), "--spawn", "random", "--lifelong",
           "--steps", str(args.steps), "--seed", str(seed), "--quiet", "--out", out_dir] \
        + planner_args(planner) + shlex.split(args.extra)
    t0 = time.perf_counter()
    proc = subprocess.run(cmd, capture_output=True, text=True)
    wall = time.perf_counter() - t0
    log = proc.stdout + proc.stderr
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "log.txt"), "w") as f:
        f.write(log)
    if not args.keep:
        for f in ("trajectory.csv", "map.txt"):
            try:
                os.remove(os.path.join(out_dir, f))
            except FileNotFoundError:
                pass
    if proc.returncode not in (0, 2) or "ERROR" in log:
        return {"planner": planner, "robots": robots, "seed": seed, "error": log[-600:]}

    def val(label, cast=int):
        m = re.search(rf"^{re.escape(label)}\s*:\s*([-\d.]+)", log, re.M)
        return cast(m.group(1)) if m else 0

    pm = re.search(r"planning time\s*:\s*([\d.]+) ms total, ([\d.]+) ms avg / ([\d.]+) ms max", log)
    return {
        "planner": planner, "robots": robots, "seed": seed,
        "goals_completed": val("goals completed"),
        "deaths": val("robots died"), "stalls": val("stall warnings"),
        "moves": val("total moves"),
        "plan_ms_total": float(pm.group(1)), "plan_ms_avg_step": float(pm.group(2)),
        "plan_ms_max_step": float(pm.group(3)), "run_seconds": round(wall, 2), "error": "",
    }


def mean_sd(vals):
    if not vals:
        return None, None
    return statistics.mean(vals), (statistics.stdev(vals) if len(vals) > 1 else 0.0)


def plots(rows, args, base):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("(matplotlib missing: no plots)")
        return
    colors = {"pibt": "#2f855a", "pibt-noswap": "#9ae6b4", "lacam": "#6b46c1",
              "lacam-noswap": "#b794f4", "cbs": "#c53030", "ecbs": "#b7791f"}
    for key, fname, ylabel, logy in (("goals_completed", "goals.png", f"goals completed in {args.steps} steps", False),
                                     ("plan_ms_avg_step", "planning_time.png", "planning time per step (ms)", True)):
        fig, ax = plt.subplots(figsize=(7.5, 4.8), dpi=130)
        for planner in args.planners:
            xs, ms, sds = [], [], []
            for n in args.robots:
                m, sd = mean_sd([r[key] for r in rows if r["planner"] == planner and r["robots"] == n])
                if m is not None:
                    xs.append(n), ms.append(m), sds.append(sd)
            ax.errorbar(xs, ms, yerr=sds, marker="o", capsize=3, lw=2,
                        color=colors.get(planner), label=LABEL.get(planner, planner))
        ax.set_xlabel(f"robots ({args.chargers})")
        ax.set_ylabel(ylabel)
        if logy:
            ax.set_yscale("log")
        ax.set_xticks(args.robots)
        ax.grid(alpha=0.3)
        ax.legend(frameon=False)
        ax.set_title(f"{os.path.basename(args.map).replace('{robots}', 'N')}, mean ± sd over seeds {args.seeds}", fontsize=10)
        fig.tight_layout()
        fig.savefig(os.path.join(base, fname))
        plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--map", default=os.path.join(ROOT, "examples", "scattered_map.txt"))
    p.add_argument("--robots", type=int, nargs="+", default=[10, 20, 30, 40, 50])
    p.add_argument("--planners", nargs="+", default=["pibt", "lacam", "cbs"],
                   help="any of pibt, lacam, cbs, ecbs, pibt-noswap, lacam-noswap")
    p.add_argument("--seeds", default="1-5", help="e.g. 1-5 or 1,3,7 (default 1-5)")
    p.add_argument("--steps", type=int, default=1000)
    p.add_argument("--workers", type=int, default=4)
    p.add_argument("--extra", default="",
                   help="other simulator options; use the = form, e.g. --extra=\"--battery 60\"")
    p.add_argument("--random-battery", action="store_true",
                   help="robots start with random battery (always enough to reach the nearest charger)")
    p.add_argument("--tag", default="", help="suffix for the output folder, e.g. random_battery")
    p.add_argument("--keep", action="store_true", help="keep each run's trajectory (large for many robots)")
    args = p.parse_args()
    args.map = os.path.abspath(args.map)
    if args.random_battery:
        args.extra = (args.extra + " --random-battery").strip()
    if not os.path.exists(BIN):
        sys.exit("build first: cmake -S . -B build && cmake --build build")
    counts = {}
    for n in args.robots:
        path = args.map.replace("{robots}", str(n))
        if not os.path.exists(path):
            sys.exit(f"no map {path}")
        with open(path) as f:
            counts[n] = f.read().count("C")
    args.chargers = (f"{counts[args.robots[0]]} chargers" if len(set(counts.values())) == 1
                     else "chargers: " + ", ".join(str(counts[n]) for n in args.robots))
    for pl in args.planners:
        planner_args(pl)

    stem = os.path.basename(args.map).replace(".txt", "").replace("_map", "").replace("_r{robots}", "_perN")
    base = os.path.join(ROOT, "output", f"lifelong_{stem}" + (f"_{args.tag}" if args.tag else ""))
    os.makedirs(base, exist_ok=True)
    seeds = parse_seeds(args.seeds)
    jobs = [(args, pl, n, s, os.path.join(base, f"{pl}_r{n}_seed{s}"))
            for n in args.robots for pl in args.planners for s in seeds]
    # Slowest first (big fleets, search planners), so the pool stays busy to the end.
    jobs.sort(key=lambda j: (-j[2], j[1] == "pibt"))

    rows, t0 = [], time.perf_counter()
    print(f"{len(jobs)} runs, {args.workers} at a time ...")
    with cf.ProcessPoolExecutor(max_workers=args.workers) as pool:
        for k, r in enumerate(pool.map(run_one, jobs), 1):
            if r["error"]:
                sys.exit(f"{r['planner']} {r['robots']} robots seed {r['seed']} failed:\n{r['error']}")
            rows.append(r)
            print(f"[{k:3d}/{len(jobs)}] {r['planner']:12s} {r['robots']:3d} robots seed {r['seed']:3d}: "
                  f"{r['goals_completed']:5d} goals, {r['deaths']} died, planning {r['plan_ms_total'] / 1000:6.1f} s")
    rows.sort(key=lambda r: (r["robots"], args.planners.index(r["planner"]), r["seed"]))

    with open(os.path.join(base, "results.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=[k for k in rows[0] if k != "error"], extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)

    lines = [f"# Lifelong benchmark: {os.path.basename(args.map).replace('{robots}', 'N')} ({args.chargers}), {args.steps} steps, endless random tasks",
             "", f"Random spawn (same cells and task streams for every planner per seed), seeds {args.seeds}"
             + (f", {args.extra}" if args.extra else "") + ". Mean ± sd over seeds.", "",
             "| robots | planner | goals completed | per robot | deaths | stalls | planning / run (s) "
             "| per step (ms) | slowest step (ms) |",
             "|---|---|---|---|---|---|---|---|---|"]
    for n in args.robots:
        for pl in args.planners:
            rs = [r for r in rows if r["robots"] == n and r["planner"] == pl]
            g, gsd = mean_sd([r["goals_completed"] for r in rs])
            pt, _ = mean_sd([r["plan_ms_total"] / 1000 for r in rs])
            ps, _ = mean_sd([r["plan_ms_avg_step"] for r in rs])
            lines.append(f"| {n} | {LABEL.get(pl, pl)} | {g:.0f} ± {gsd:.0f} | {g / n:.1f} | "
                         f"{sum(r['deaths'] for r in rs)} | {sum(r['stalls'] for r in rs)} | {pt:.2f} | "
                         f"{ps:.3f} | {max(r['plan_ms_max_step'] for r in rs):.1f} |")
    summary = "\n".join(lines) + "\n"
    with open(os.path.join(base, "summary.md"), "w") as f:
        f.write(summary)
    plots(rows, args, base)
    print()
    print(summary)
    print(f"done in {time.perf_counter() - t0:.0f} s; results in {os.path.relpath(base, ROOT)}/"
          "{results.csv, summary.md, goals.png, planning_time.png}")


if __name__ == "__main__":
    main()
