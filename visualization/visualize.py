#!/usr/bin/env python3
"""Visualize robot trajectories from warehouse_mapf.

Reads output/map.txt and output/trajectory.csv (written by ./build/warehouse_mapf)
and shows either an animation or a static plot of every robot's path.

Usage (from the final_project folder):
    python3 visualization/visualize.py                    # animate
    python3 visualization/visualize.py --static           # all paths in one image
    python3 visualization/visualize.py --save run.gif     # save animation (.gif or .mp4)
    python3 visualization/visualize.py --static --save paths.png
    python3 visualization/visualize.py --robots 0 3 7     # only some robots

Animation keys: space = pause/resume, left/right arrow = step one timestep,
               up/down arrow = faster/slower.
    python3 visualization/visualize.py --paused           # start paused, step with arrows
"""

import argparse
import csv
import os
import sys
from collections import defaultdict

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import animation
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(HERE)

FREE, SHELF, CHARGER = 0, 1, 2
MAP_COLORS = ListedColormap(["#f7f7f5", "#5b5b5b", "#cfe8cf"])

STATE_STYLE = {  # state -> (marker edge colour, short label)
    "to_task": ("black", "task"),
    "to_charger": ("#d62728", "to charger"),
    "queued": ("#ff7f0e", "queued"),
    "charging": ("#2ca02c", "charging"),
    "done": ("#999999", "done"),
}


# ---------------------------------------------------------------- loading
def load_map(path):
    with open(path) as f:
        lines = [ln.rstrip("\n") for ln in f if ln.strip("\n")]
    h, w = len(lines), max(len(ln) for ln in lines)
    grid = np.zeros((h, w), dtype=int)
    for y, ln in enumerate(lines):
        for x, ch in enumerate(ln):
            if ch == "@":
                grid[y, x] = SHELF
            elif ch == "C":
                grid[y, x] = CHARGER
    return grid


def load_trajectory(path):
    """Returns (T, robot ids, dict of numpy arrays indexed [t, robot_index], state list)."""
    rows = defaultdict(dict)  # t -> robot -> row
    robots = set()
    with open(path) as f:
        for r in csv.DictReader(f):
            if r["t"] == "t":  # tolerate a repeated header line
                continue
            t, rid = int(r["t"]), int(r["robot"])
            rows[t][rid] = r
            robots.add(rid)
    robots = sorted(robots)
    T = max(rows) + 1
    n = len(robots)
    data = {k: np.zeros((T, n)) for k in ("x", "y", "gx", "gy", "battery", "tasks")}
    states = [[""] * n for _ in range(T)]
    last = {}
    for t in range(T):
        for i, rid in enumerate(robots):
            r = rows[t].get(rid, last.get(rid))  # hold last row if a robot is missing
            if r is None:
                continue
            last[rid] = r
            data["x"][t, i] = int(r["x"])
            data["y"][t, i] = int(r["y"])
            data["gx"][t, i] = int(r["goal_x"])
            data["gy"][t, i] = int(r["goal_y"])
            data["battery"][t, i] = float(r["battery"])
            data["tasks"][t, i] = int(r["tasks_done"])
            states[t][i] = r["state"]
    return T, robots, data, states


def robot_colors(n):
    cmap = plt.get_cmap("tab10" if n <= 10 else "tab20")
    return [cmap(i % cmap.N) for i in range(n)]


def draw_map(ax, grid):
    h, w = grid.shape
    ax.imshow(grid, cmap=MAP_COLORS, vmin=0, vmax=2, origin="upper",
              extent=(-0.5, w - 0.5, h - 0.5, -0.5), interpolation="nearest")
    ax.set_xticks(np.arange(-0.5, w, 1), minor=True)
    ax.set_yticks(np.arange(-0.5, h, 1), minor=True)
    ax.grid(which="minor", color="#dddddd", linewidth=0.4)
    ax.tick_params(which="minor", length=0)
    step = 5 if max(h, w) > 20 else 1
    ax.set_xticks(range(0, w, step))
    ax.set_yticks(range(0, h, step))
    ax.set_xlim(-0.5, w - 0.5)
    ax.set_ylim(h - 0.5, -0.5)  # (0,0) top-left, y grows downward, like the simulator
    ax.set_aspect("equal")


# ---------------------------------------------------------------- static plot
def plot_static(grid, T, robots, data, states, sel, colors):
    fig, ax = plt.subplots(figsize=(11, 7.5))
    draw_map(ax, grid)
    n = len(sel)
    for k, i in enumerate(sel):
        # small per-robot offset so overlapping paths stay distinguishable
        off = (k - (n - 1) / 2) * min(0.5 / max(n, 1), 0.06)
        xs, ys = data["x"][:, i] + off, data["y"][:, i] + off
        ax.plot(xs, ys, "-", color=colors[i], lw=1.6, alpha=0.8, label=f"robot {robots[i]}")
        ax.plot(xs[0], ys[0], "o", color=colors[i], ms=9, mec="black")
        ax.plot(xs[-1], ys[-1], "s", color=colors[i], ms=8, mec="black")
        # goal cells the robot was heading to while on task
        goals = {(int(gx), int(gy)) for gx, gy, s in
                 zip(data["gx"][:, i], data["gy"][:, i], [st[i] for st in states])
                 if s == "to_task"}
        for gx, gy in goals:
            ax.plot(gx, gy, "*", color=colors[i], ms=12, mec="black", mew=0.6)
    ax.set_title(f"Robot paths over {T - 1} steps   (o start, ■ end, ★ task goals)")
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1), fontsize=8)
    fig.tight_layout()
    return fig


# ---------------------------------------------------------------- animation
def animate(grid, T, robots, data, states, sel, colors, args):
    n = len(robots)
    cap = args.battery or max(data["battery"].max(), 1.0)

    fig = plt.figure(figsize=(14, 7))
    gs = fig.add_gridspec(1, 2, width_ratios=[3, 1.4], wspace=0.15, left=0.04, right=0.98)
    ax = fig.add_subplot(gs[0])
    axb = fig.add_subplot(gs[1])
    draw_map(ax, grid)

    trails = [ax.plot([], [], "-", color=colors[i], lw=2, alpha=0.55)[0] for i in sel]
    goal_lines = [ax.plot([], [], ":", color=colors[i], lw=1, alpha=0.7)[0] for i in sel]
    goals = ax.scatter(np.zeros(len(sel)), np.zeros(len(sel)), marker="*", s=180,
                       c=[colors[i] for i in sel], edgecolors="black", linewidths=0.6, zorder=4)
    bots = ax.scatter(np.zeros(len(sel)), np.zeros(len(sel)), s=230,
                      c=[colors[i] for i in sel], edgecolors="black", linewidths=1.5, zorder=5)
    labels = [ax.text(0, 0, str(robots[i]), ha="center", va="center", fontsize=7,
                      fontweight="bold", color="white", zorder=6) for i in sel]
    title = ax.set_title("")
    ax.legend(handles=[Patch(fc="#5b5b5b", label="shelf"), Patch(fc="#cfe8cf", label="charger")]
              + [Patch(fc="white", ec=c, lw=2, label=lbl) for c, lbl in STATE_STYLE.values()],
              loc="upper center", bbox_to_anchor=(0.5, -0.06), ncol=6, fontsize=8, frameon=False)

    # battery panel
    ypos = np.arange(len(sel))
    bars = axb.barh(ypos, np.zeros(len(sel)), color=[colors[i] for i in sel], edgecolor="black")
    axb.set_yticks(ypos)
    axb.set_yticklabels([f"r{robots[i]}" for i in sel])
    axb.invert_yaxis()
    axb.set_xlim(0, cap)
    axb.set_xlabel("battery")
    bar_text = [axb.text(cap * 0.02, y, "", va="center", fontsize=7) for y in ypos]
    axb.set_title("battery / tasks")

    state = {"t": 0, "paused": args.paused}

    def draw(t):
        t = int(np.clip(t, 0, T - 1))
        lo = 0 if args.trail < 0 else max(0, t - args.trail)
        xy = np.column_stack([data["x"][t, sel], data["y"][t, sel]])
        gxy = np.column_stack([data["gx"][t, sel], data["gy"][t, sel]])
        bots.set_offsets(xy)
        bots.set_edgecolors([STATE_STYLE.get(states[t][i], ("black",))[0] for i in sel])
        show_goal = [states[t][i] == "to_task" for i in sel]
        goals.set_offsets(np.where(np.array(show_goal)[:, None], gxy, np.nan))
        for k, i in enumerate(sel):
            trails[k].set_data(data["x"][lo:t + 1, i], data["y"][lo:t + 1, i])
            labels[k].set_position(xy[k])
            if show_goal[k]:
                goal_lines[k].set_data([xy[k, 0], gxy[k, 0]], [xy[k, 1], gxy[k, 1]])
            else:
                goal_lines[k].set_data([], [])
            b = data["battery"][t, i]
            bars[k].set_width(b)
            bars[k].set_alpha(0.35 if states[t][i] == "done" else 0.9)
            lbl = STATE_STYLE.get(states[t][i], ("", states[t][i]))[1]
            bar_text[k].set_text(f"{b:.0f}  {int(data['tasks'][t, i])} done  {lbl}")
        total = int(data["tasks"][t].sum())
        title.set_text(f"t = {t} / {T - 1}    goals reached = {total}"
                       + ("    [paused]" if state["paused"] else ""))
        return [bots, goals, title, *trails, *goal_lines, *labels, *bars, *bar_text]

    if args.save:
        frames = range(0, T, args.every)
        anim = animation.FuncAnimation(fig, draw, frames=frames, interval=1000 / args.fps, blit=False)
        ext = os.path.splitext(args.save)[1].lower()
        writer = animation.PillowWriter(fps=args.fps) if ext == ".gif" else animation.FFMpegWriter(fps=args.fps)
        print(f"saving {len(frames)} frames to {args.save} ...")
        anim.save(args.save, writer=writer, dpi=args.dpi)
        print("done")
        return None

    def frames():
        while True:
            yield state["t"]
            if not state["paused"]:
                state["t"] = (state["t"] + args.every) if state["t"] < T - 1 else 0

    def on_key(event):
        if event.key == " ":
            state["paused"] = not state["paused"]
        elif event.key == "right":
            state["t"] = min(T - 1, state["t"] + 1)
        elif event.key == "left":
            state["t"] = max(0, state["t"] - 1)
        elif event.key in ("up", "down"):
            args.fps = min(60, args.fps * 1.5) if event.key == "up" else max(0.5, args.fps / 1.5)
            anim.event_source.interval = 1000 / args.fps
            print(f"fps = {args.fps:.1f}")
        draw(state["t"])
        fig.canvas.draw_idle()

    fig.canvas.mpl_connect("key_press_event", on_key)
    anim = animation.FuncAnimation(fig, draw, frames=frames, interval=1000 / args.fps,
                                   blit=False, cache_frame_data=False)
    return anim


# ---------------------------------------------------------------- main
def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--map", default=os.path.join(PROJECT, "output", "map.txt"))
    p.add_argument("--traj", default=os.path.join(PROJECT, "output", "trajectory.csv"))
    p.add_argument("--static", action="store_true", help="plot all paths in one image instead of animating")
    p.add_argument("--save", help="save to file (.gif/.mp4 for animation, .png/.pdf for --static)")
    p.add_argument("--robots", type=int, nargs="+", help="only show these robot ids")
    p.add_argument("--fps", type=float, default=2, help="animation frames per second (default 2)")
    p.add_argument("--paused", action="store_true", help="start paused; step with the arrow keys")
    p.add_argument("--every", type=int, default=1, help="advance this many steps per frame (default 1)")
    p.add_argument("--trail", type=int, default=15, help="trail length in steps, -1 = full path (default 15)")
    p.add_argument("--battery", type=float, help="battery capacity for the bar scale (default: max seen)")
    p.add_argument("--dpi", type=int, default=100)
    args = p.parse_args()

    for f in (args.map, args.traj):
        if not os.path.exists(f):
            sys.exit(f"missing {f} -- run ./build/warehouse_mapf first")

    grid = load_map(args.map)
    T, robots, data, states = load_trajectory(args.traj)
    colors = robot_colors(len(robots))
    sel = list(range(len(robots)))
    if args.robots:
        sel = [i for i, rid in enumerate(robots) if rid in set(args.robots)]
        if not sel:
            sys.exit(f"none of robots {args.robots} found (have {robots})")
    print(f"map {grid.shape[1]}x{grid.shape[0]}, {len(robots)} robots, {T} timesteps")

    if args.static:
        fig = plot_static(grid, T, robots, data, states, sel, colors)
        if args.save:
            fig.savefig(args.save, dpi=args.dpi * 1.5, bbox_inches="tight")
            print(f"saved {args.save}")
            return
        plt.show()
        return

    anim = animate(grid, T, robots, data, states, sel, colors, args)
    if anim is not None:
        plt.show()


if __name__ == "__main__":
    main()
