#!/usr/bin/env python3
"""Visualize a warehouse_mapf run (output/map.txt + output/trajectory.csv).

The look follows the team's CBS_battery_lifelong_MAPF visualizer: a 1920x1080
dashboard with the map on the left (robots with a battery ring, target tiles,
charger icons, fading trails, a burst when a goal is reached) and, on the right,
a header with live counts, a battery bar per robot, a "What just happened" feed
and a legend.

Usage (from the final_project folder):
    python3 visualization/visualize.py                        # play in a window
    python3 visualization/visualize.py --fps 6                # faster (steps per second)
    python3 visualization/visualize.py --start 30 --end 60    # only part of the run
    python3 visualization/visualize.py --robots 7 9           # only some robots
    python3 visualization/visualize.py --save run.mp4         # save a video (.mp4 needs ffmpeg, or .gif)
    python3 visualization/visualize.py --still 40 --save t40.png   # one frame as a picture
    python3 visualization/visualize.py --static --save paths.png   # every robot's whole path
    python3 visualization/visualize.py --map output/x/map.txt --traj output/x/trajectory.csv

Keys in the window: space = pause/resume, left/right = one step back/forward,
up/down = faster/slower.

The dotted line from a robot is the shortest route from where it is to its
current goal (8-connected, no corner cutting, diagonal 1.5). The run does not
record each planner's own plan, so this is the route ignoring other robots.
"""

import argparse
import csv
import heapq
import os
import sys
from collections import defaultdict

import matplotlib
import numpy as np

if "--save" in sys.argv:  # no window needed: render off screen
    matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import animation  # noqa: E402
from matplotlib.collections import LineCollection, PatchCollection  # noqa: E402
from matplotlib.colors import to_rgba  # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle, Wedge  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(HERE)

from matplotlib import font_manager  # noqa: E402

# Inter if it is installed (as in the team visualizer), otherwise the usual fallbacks.
# Only installed fonts are listed, so matplotlib does not warn about missing ones.
_installed = {f.name for f in font_manager.fontManager.ttflist}
plt.rcParams["font.family"] = [f for f in ("Inter", "DejaVu Sans", "Arial") if f in _installed] or ["sans-serif"]
plt.rcParams["text.color"] = "black"

# Robot colours: the team visualizer's ten, plus six more for up to 16 robots.
COLORS = ["#2f855a", "#6b46c1", "#c53030", "#b83280", "#8b5e34",
          "#b7950b", "#2c7a7b", "#6b8e23", "#4a4a4a", "#d96c6c",
          "#2b6cb0", "#dd6b20", "#805ad5", "#00838f", "#9c4221", "#4c51bf"]
WALL, WALL_SHADOW, GRIDLINE = "#4f4f4f", "#dcdcdc", "#eeeeee"
CARD, CHARGER, CHARGE_FILL = "#f2f2f2", "#ffd84d", "#ffe680"
DONE_FILL, DEAD_FILL = "#e6e6e6", "#5a5a5a"
TRAIL, PULSE_STEPS, ROUTE_STEPS = 7, 5, 10
W, H, DPI = 19.2, 10.8, 100

FREE, SHELF, CHARGER_CELL = 0, 1, 2
NEEDS_CHARGE = ("to_charger", "queued", "charging")

# lightning bolt inside a unit cell (x right, y down)
BOLT = [(0.58, 0.14), (0.30, 0.56), (0.48, 0.56), (0.40, 0.88), (0.72, 0.42), (0.53, 0.42)]


def color(i):
    return COLORS[i % len(COLORS)]


def light(i):
    """Pale version of robot i's colour (for its target tile)."""
    r, g, b, _ = to_rgba(color(i))
    return (0.8 + 0.2 * r, 0.8 + 0.2 * g, 0.8 + 0.2 * b)


def center(x, y):
    return x + 0.5, y + 0.5


# ---------------------------------------------------------------- loading
def load_map(path):
    with open(path) as f:
        lines = [ln.rstrip("\n") for ln in f if ln.strip("\n")]
    h, w = len(lines), max(len(ln) for ln in lines)
    grid = np.zeros((h, w), dtype=int)
    for y, ln in enumerate(lines):
        for x, ch in enumerate(ln):
            if ch in "@T":
                grid[y, x] = SHELF
            elif ch == "C":
                grid[y, x] = CHARGER_CELL
    return grid


def load_trajectory(path):
    """Arrays indexed [t, robot]: x, y, gx, gy, battery, tasks; states[t][robot]."""
    rows = defaultdict(dict)
    robots = set()
    with open(path) as f:
        for r in csv.DictReader(f):
            if r["t"] == "t":
                continue
            t, rid = int(r["t"]), int(r["robot"])
            rows[t][rid] = r
            robots.add(rid)
    robots = sorted(robots)
    T, n = max(rows) + 1, len(robots)
    D = {k: np.zeros((T, n)) for k in ("x", "y", "gx", "gy", "battery", "tasks")}
    states = [[""] * n for _ in range(T)]
    last = {}
    for t in range(T):
        for i, rid in enumerate(robots):
            r = rows[t].get(rid, last.get(rid))  # hold the last row if one is missing
            if r is None:
                continue
            last[rid] = r
            D["x"][t, i], D["y"][t, i] = int(r["x"]), int(r["y"])
            D["gx"][t, i], D["gy"][t, i] = int(r["goal_x"]), int(r["goal_y"])
            D["battery"][t, i] = float(r["battery"])
            D["tasks"][t, i] = int(r["tasks_done"])
            states[t][i] = r["state"]
    return T, robots, D, states


# ---------------------------------------------------------------- routes
class Routes:
    """Shortest routes to a goal (Dijkstra from the goal, cached per goal)."""

    def __init__(self, grid):
        self.grid = grid
        self.h, self.w = grid.shape
        self.cache = {}

    def free(self, x, y):
        return 0 <= x < self.w and 0 <= y < self.h and self.grid[y, x] != SHELF

    def moves(self, x, y):
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if (dx or dy) and self.free(x + dx, y + dy):
                    if dx and dy and not (self.free(x + dx, y) and self.free(x, y + dy)):
                        continue  # no corner cutting
                    yield x + dx, y + dy, (1.5 if dx and dy else 1.0)

    def dist(self, goal):
        if goal not in self.cache:
            d = np.full((self.h, self.w), np.inf)
            d[goal[1], goal[0]] = 0.0
            pq = [(0.0, goal)]
            while pq:
                g, (x, y) = heapq.heappop(pq)
                if g > d[y, x]:
                    continue
                for nx, ny, c in self.moves(x, y):
                    if g + c < d[ny, nx]:
                        d[ny, nx] = g + c
                        heapq.heappush(pq, (g + c, (nx, ny)))
            self.cache[goal] = d
        return self.cache[goal]

    def route(self, start, goal, steps):
        """Up to `steps` cells after `start` on a shortest route to `goal`."""
        d = self.dist(goal)
        cell, out = start, []
        for _ in range(steps):
            if cell == goal or not np.isfinite(d[cell[1], cell[0]]):
                break
            cell = min(((nx, ny, c) for nx, ny, c in self.moves(*cell)),
                       key=lambda m: m[2] + d[m[1], m[0]])[:2]
            out.append(cell)
        return out


# ---------------------------------------------------------------- events
def describe(T, D, states):
    """msgs[k] = plain-English things that happened between step k-1 and k."""
    n = D["x"].shape[1]
    msgs = [[] for _ in range(T)]
    for k in range(1, T):
        for i in range(n):
            a, b = states[k - 1][i], states[k][i]
            x, y = int(D["x"][k, i]), int(D["y"][k, i])
            bat = D["battery"][k, i]
            if D["tasks"][k, i] > D["tasks"][k - 1, i]:
                msgs[k].append(f"robot {i} reached a goal at ({x},{y}), {int(D['tasks'][k, i])} done")
            if a == b:
                continue
            if b == "to_charger":
                msgs[k].append(f"robot {i}: battery {bat:.0f}% → going to charge at "
                               f"({int(D['gx'][k, i])},{int(D['gy'][k, i])})")
            elif b == "queued":
                msgs[k].append(f"robot {i} waits its turn for a charger ({bat:.0f}%)")
            elif b == "charging" and a != "charging":
                msgs[k].append(f"robot {i} docked at charger ({x},{y}), {bat:.0f}%")
            elif b == "done":
                msgs[k].append(f"robot {i} finished its goal list → parking")
            elif b == "dead":
                why = "ran out of battery" if bat <= 0 else "broke down"
                msgs[k].append(f"robot {i} {why} at ({x},{y}) and stops for good")
            if a == "charging" and b in ("to_task", "done") and bat >= 99:
                msgs[k].append(f"robot {i} charged to full")
    return msgs


# ---------------------------------------------------------------- drawing helpers
def card(fig, x, y, w, h):
    fig.patches.append(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.012",
                                      transform=fig.transFigure, fc=CARD, ec="none", zorder=-5))


def draw_base(ax, grid):
    """Floor, grid lines, shelves with a drop shadow, chargers with a bolt."""
    h, w = grid.shape
    ax.set_facecolor("white")
    for k in range(h + 1):
        ax.axhline(k, color=GRIDLINE, lw=0.7, zorder=0.2)
    for k in range(w + 1):
        ax.axvline(k, color=GRIDLINE, lw=0.7, zorder=0.2)
    walls = [(x, y) for y in range(h) for x in range(w) if grid[y, x] == SHELF]
    ax.add_collection(PatchCollection([Rectangle((x + 0.13, y + 0.13), 1, 1) for x, y in walls],
                                      fc=WALL_SHADOW, ec="none", zorder=0.4))
    ax.add_collection(PatchCollection([Rectangle((x, y), 1, 1) for x, y in walls],
                                      fc=WALL, ec=WALL, lw=0.3, zorder=0.5))
    for y in range(h):
        for x in range(w):
            if grid[y, x] == CHARGER_CELL:
                ax.add_patch(FancyBboxPatch((x + 0.07, y + 0.07), 0.86, 0.86,
                                            boxstyle="round,pad=0,rounding_size=0.18",
                                            fc=CHARGER, ec="black", lw=1.4, zorder=1))
                ax.add_patch(Polygon([(x + bx, y + by) for bx, by in BOLT], closed=True,
                                     fc="black", ec="none", zorder=1.1))
    ax.set_xlim(0, w)
    ax.set_ylim(h, 0)  # (0,0) top-left, y down, like the simulator
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for s in ax.spines.values():
        s.set_linewidth(2)
        s.set_color("black")


def cell_points(fig, ax, grid):
    """Size of one grid cell on screen, in points."""
    ax.apply_aspect()
    return ax.get_position().width * fig.get_figwidth() * 72.0 / grid.shape[1]


# ---------------------------------------------------------------- the map
class Scene:
    def __init__(self, fig, ax, grid, T, D, states, sel, capacity):
        self.T, self.D, self.states, self.sel, self.B = T, D, states, sel, capacity
        self.routes = Routes(grid)
        draw_base(ax, grid)
        cell = cell_points(fig, ax, grid)
        label_size = float(np.clip(0.38 * cell, 4, 11))
        ls = float(np.clip(cell / 30.0, 0.35, 1.0))  # thinner lines on big maps

        self.tgt, self.tgt_txt, self.route, self.trail = [], [], [], []
        self.shadow, self.ring_bg, self.ring, self.body, self.label, self.pulse, self.cross = \
            ([] for _ in range(7))
        for i in sel:
            col = color(i)
            self.tgt.append(ax.add_patch(FancyBboxPatch((0, 0), 0.7, 0.7,
                                                        boxstyle="round,pad=0,rounding_size=0.14",
                                                        fc=light(i), ec=col, lw=2 * ls, zorder=2)))
            self.tgt_txt.append(ax.text(0, 0, str(i), ha="center", va="center", color=col,
                                        fontsize=label_size - 1, weight="bold", zorder=2.1, clip_on=True))
            self.route.append(ax.plot([], [], color=col, lw=1.6 * ls, ls=(0, (1, 2.2)),
                                      solid_capstyle="round", zorder=2.4)[0])
            self.trail.append(ax.add_collection(LineCollection([], lw=4 * ls, capstyle="round", zorder=2.5)))
            self.shadow.append(ax.add_patch(Circle((0, 0), 0.44, fc="#000000", alpha=0.12, ec="none",
                                                   zorder=2.9)))
            self.ring_bg.append(ax.add_patch(Wedge((0, 0), 0.5, 0, 360, width=0.13, fc="#dedede",
                                                   ec="none", zorder=3)))
            self.ring.append(ax.add_patch(Wedge((0, 0), 0.5, 270, 360, width=0.13, fc=col,
                                                ec="none", zorder=3.05)))
            self.body.append(ax.add_patch(Circle((0, 0), 0.36, fc="white", ec=col, lw=2 * ls, zorder=3.1)))
            self.label.append(ax.text(0, 0, str(i), ha="center", va="center", fontsize=label_size,
                                      weight="bold", zorder=3.2, clip_on=True))
            self.pulse.append(ax.add_patch(Circle((0, 0), 0.5, fill=False, ec=col, lw=2.5 * ls,
                                                  zorder=2.8, visible=False)))
            self.cross.append(ax.plot([], [], color="white", lw=2.2 * ls, zorder=3.3,
                                      solid_capstyle="round")[0])

        self.reached = defaultdict(list)  # step -> [(robot slot, cell)]
        for k in range(1, T):
            for slot, i in enumerate(sel):
                if D["tasks"][k, i] > D["tasks"][k - 1, i]:
                    self.reached[k].append((slot, (int(D["x"][k, i]), int(D["y"][k, i]))))

    def pos(self, k, s, i):
        k1 = min(k + 1, self.T - 1)
        x = self.D["x"][k, i] + (self.D["x"][k1, i] - self.D["x"][k, i]) * s
        y = self.D["y"][k, i] + (self.D["y"][k1, i] - self.D["y"][k, i]) * s
        return center(x, y)

    def battery(self, k, s, i):
        k1 = min(k + 1, self.T - 1)
        b0, b1 = self.D["battery"][k, i], self.D["battery"][k1, i]
        return max(0.0, b0 + (b1 - b0) * s)

    def draw(self, k, s):
        D = self.D
        for slot, i in enumerate(self.sel):
            st = self.states[k][i]
            x, y = self.pos(k, s, i)
            dead = st == "dead"
            self.shadow[slot].center = (x + 0.06, y + 0.09)
            self.ring_bg[slot].set_center((x, y))
            self.ring[slot].set_center((x, y))
            frac = min(1.0, self.battery(k, s, i) / self.B)
            self.ring[slot].set_theta1(270)
            self.ring[slot].set_theta2(270 + 360 * max(frac, 0.001))
            self.body[slot].center = (x, y)
            self.body[slot].set_facecolor(DEAD_FILL if dead else CHARGE_FILL if st in NEEDS_CHARGE
                                          else DONE_FILL if st == "done" else "white")
            self.label[slot].set_position((x, y))
            self.label[slot].set_visible(not dead)
            if dead:
                self.cross[slot].set_data([x - 0.2, x + 0.2, np.nan, x - 0.2, x + 0.2],
                                          [y - 0.2, y + 0.2, np.nan, y + 0.2, y - 0.2])
            else:
                self.cross[slot].set_data([], [])

            # target tile: the goal it is working on (not shown while charging / parked / dead)
            gx, gy = int(D["gx"][k, i]), int(D["gy"][k, i])
            show_tile = st == "to_task"
            self.tgt[slot].set_visible(show_tile)
            self.tgt_txt[slot].set_visible(show_tile)
            if show_tile:
                self.tgt[slot].set_x(gx + 0.15)
                self.tgt[slot].set_y(gy + 0.15)
                self.tgt_txt[slot].set_position((gx + 0.5, gy + 0.5))

            # dotted shortest route to the current goal
            cx, cy = int(D["x"][k, i]), int(D["y"][k, i])
            if dead or (cx, cy) == (gx, gy):
                self.route[slot].set_data([], [])
            else:
                nxt = self.routes.route((cx, cy), (gx, gy), ROUTE_STEPS)
                pts = [(x, y)] + [center(px, py) for px, py in nxt[1:]]
                self.route[slot].set_data([p[0] for p in pts], [p[1] for p in pts])
                self.route[slot].set_alpha(0.95 if st in NEEDS_CHARGE else 0.5)

            # fading trail of the last few steps
            recent = [center(D["x"][j, i], D["y"][j, i]) for j in range(max(0, k - TRAIL), k + 1)] + [(x, y)]
            segs = [[recent[j], recent[j + 1]] for j in range(len(recent) - 1)]
            m = max(1, len(segs))
            self.trail[slot].set_segments(segs)
            self.trail[slot].set_color([to_rgba(color(i), 0.32 * (j + 1) / m) for j in range(len(segs))])
            self.pulse[slot].set_visible(False)

        # expanding ring where a goal was just reached
        for kk in range(max(1, k - PULSE_STEPS + 1), k + 1):
            for slot, (gx, gy) in self.reached.get(kk, []):
                age = (k - kk + s) / PULSE_STEPS
                p = self.pulse[slot]
                p.center = center(gx, gy)
                p.set_radius(0.45 + 0.7 * age)
                p.set_alpha(max(0.0, 1 - age))
                p.set_visible(True)


# ---------------------------------------------------------------- side panel
class BatteryPanel:
    """One bar per robot. With more than MAX_ROWS robots it shows only the
    MAX_ROWS lowest batteries at each moment (dead robots left out), re-sorted
    every frame, so a big fleet stays readable."""
    SUFFIX = {"to_charger": "  → charger", "queued": "  queued", "charging": "  charging",
              "done": "  done", "dead": "  DEAD"}
    MAX_ROWS = 20

    def __init__(self, fig, rect, sel, B):
        self.sel = list(sel)
        self.dynamic = len(sel) > self.MAX_ROWS
        n = min(len(sel), self.MAX_ROWS)
        bx = fig.add_axes(rect)
        bx.set_xlim(-0.14 * B, 1.55 * B)
        bx.set_ylim(n - 0.5, -0.5)
        bx.axis("off")
        row_pt = rect[3] * H * 72 / max(n, 1)  # height of one row in points
        line_w = min(13.0, 0.55 * row_pt)
        icon = min(330.0, (0.9 * row_pt) ** 2)
        size = float(np.clip(0.5 * row_pt, 7, 12.5))
        self.icon, self.num, self.fg, self.txt = [], [], [], []
        for row in range(n):
            i = self.sel[row]
            self.icon.append(bx.scatter([-0.07 * B], [row], s=icon, fc="white", ec=color(i), lw=2, zorder=3))
            self.num.append(bx.text(-0.07 * B, row, str(i), ha="center", va="center", fontsize=size - 2.5,
                                    weight="bold", zorder=4))
            bx.plot([0, B], [row, row], color="#dcdcdc", lw=line_w, solid_capstyle="round")
            self.fg.append(bx.plot([0, B], [row, row], color=color(i), lw=line_w, solid_capstyle="round")[0])
            self.txt.append(bx.text(1.05 * B, row, "", va="center", fontsize=size))

    def title(self):
        if self.dynamic:
            return f"Battery  ({self.MAX_ROWS} lowest of {len(self.sel)} robots)"
        return "Battery"

    def update(self, values, states):
        rows = list(zip(self.sel, values, states))
        if self.dynamic:
            alive = [r for r in rows if r[2] != "dead"]
            rows = sorted(alive, key=lambda r: r[1])[:self.MAX_ROWS]
        for row in range(len(self.fg)):
            if row >= len(rows):  # fewer live robots than rows
                self.fg[row].set_data([], [])
                self.txt[row].set_text("")
                self.num[row].set_text("")
                self.icon[row].set_visible(False)
                continue
            i, b, st = rows[row]
            if self.dynamic:  # the robot in this row changes from frame to frame
                self.fg[row].set_color(color(i))
                self.icon[row].set_edgecolor(color(i))
                self.icon[row].set_visible(True)
                self.num[row].set_text(str(i))
            self.fg[row].set_data([0, max(b, 0.5)], [row, row])
            self.txt[row].set_text(f"{b:3.0f}%" + self.SUFFIX.get(st, ""))


def legend_card(fig, rect, size=12.5):
    """Legend drawn with the same icons as the map."""
    lx = fig.add_axes(rect)
    lx.set_xlim(0, 20)
    lx.set_ylim(3.2, 0)
    lx.axis("off")
    lx.set_aspect("equal")
    col, pale = color(1), light(1)

    def robot(cx, cy, frac, fill):
        lx.add_patch(Wedge((cx, cy), 0.5, 0, 360, width=0.13, fc="#dedede", ec="none"))
        lx.add_patch(Wedge((cx, cy), 0.5, 270, 270 + 360 * frac, width=0.13, fc=col, ec="none"))
        lx.add_patch(Circle((cx, cy), 0.36, fc=fill, ec=col, lw=2))

    robot(0.8, 0.6, 0.7, "white")
    lx.text(1.7, 0.6, "robot; ring = battery left", va="center", fontsize=size)
    robot(0.8, 1.6, 0.17, CHARGE_FILL)
    lx.text(1.7, 1.6, "yellow = needs / is charging", va="center", fontsize=size)
    lx.add_patch(FancyBboxPatch((0.45, 2.25), 0.7, 0.7, boxstyle="round,pad=0,rounding_size=0.14",
                                fc=pale, ec=col, lw=2))
    lx.text(1.7, 2.6, "tile = that robot's goal", va="center", fontsize=size)

    lx.add_patch(FancyBboxPatch((10.37, 0.17), 0.86, 0.86, boxstyle="round,pad=0,rounding_size=0.18",
                                fc=CHARGER, ec="black", lw=1.4))
    lx.add_patch(Polygon([(10.3 + bx, 0.1 + by) for bx, by in BOLT], fc="black", ec="none"))
    lx.text(11.6, 0.6, "charger;  grey robot = done", va="center", fontsize=size)
    lx.plot([10.3, 11.3], [1.6, 1.6], color=col, lw=1.8, ls=(0, (1, 2.2)))
    lx.text(11.6, 1.6, "shortest route to its goal", va="center", fontsize=size)
    lx.add_patch(Circle((10.8, 2.6), 0.42, fill=False, ec=col, lw=2.5))
    lx.text(11.6, 2.6, "ring burst = goal reached", va="center", fontsize=size)
    return lx


# ---------------------------------------------------------------- dashboard
class Dashboard:
    def __init__(self, grid, T, D, states, sel, capacity, title):
        self.T, self.D, self.states, self.sel = T, D, states, sel
        self.msgs = describe(T, D, states)
        fig = plt.figure(figsize=(W, H), dpi=DPI, facecolor="white")
        ax = fig.add_axes([0.012, 0.035, 0.517, 0.92])
        self.scene = Scene(fig, ax, grid, T, D, states, sel, capacity)

        x0, w = 0.55, 0.437
        card(fig, x0, 0.835, w, 0.12)
        fig.text(x0 + 0.015, 0.915, "MAPF Real-time Visualizer", fontsize=19, weight="bold")
        chargers = int((grid == CHARGER_CELL).sum())
        sub = title or (f"{D['x'].shape[1]} robots  ·  battery {capacity:g}%  ·  {chargers} chargers  ·  "
                        f"map {grid.shape[1]}x{grid.shape[0]}")
        fig.text(x0 + 0.015, 0.885, sub, fontsize=12.5)
        self.stats = []
        for j, lab in enumerate(["time step", "goals reached", "need charge"]):
            sx = x0 + 0.015 + j * 0.142
            fig.text(sx, 0.848, lab, fontsize=12)
            self.stats.append(fig.text(sx + (0.068 if j == 0 else 0.092), 0.845, "", fontsize=21,
                                       weight="bold"))

        card(fig, x0, 0.455, w, 0.36)
        self.panel = BatteryPanel(fig, [x0 + 0.01, 0.462, w - 0.02, 0.305], sel, capacity)
        fig.text(x0 + 0.015, 0.78, self.panel.title(), fontsize=15, weight="bold")

        card(fig, x0, 0.2, w, 0.235)
        fig.text(x0 + 0.015, 0.405, "What just happened", fontsize=15, weight="bold")
        self.feed = [fig.text(x0 + 0.015, 0.372 - j * 0.029, "", fontsize=12) for j in range(6)]

        card(fig, x0, 0.035, w, 0.145)
        legend_card(fig, [x0 + 0.012, 0.045, w - 0.024, 0.125])
        self.fig = fig
        self.history, self.history_upto = [], -1

    def _history(self, k):
        """Feed lines up to step k, only about the robots shown."""
        if k < self.history_upto:  # went backwards: rebuild
            self.history, self.history_upto = [], -1
        shown = set(self.sel)
        for kk in range(self.history_upto + 1, k + 1):
            for m in self.msgs[kk]:
                if int(m.split()[1].rstrip(":")) in shown:
                    self.history.append(f"t={kk:<4}  {m}")
        self.history_upto = k
        return self.history

    def draw(self, k, s):
        k = int(np.clip(k, 0, self.T - 1))
        D, sel = self.D, self.sel
        self.scene.draw(k, s)
        self.stats[0].set_text(str(k))
        self.stats[1].set_text(str(int(sum(D["tasks"][k, i] for i in sel))))
        self.stats[2].set_text(str(sum(self.states[k][i] in NEEDS_CHARGE for i in sel)))
        self.panel.update([self.scene.battery(k, s, i) for i in sel], [self.states[k][i] for i in sel])
        latest = self._history(k)[::-1][:len(self.feed)]
        for j, line in enumerate(self.feed):
            line.set_text(latest[j] if j < len(latest) else "")
            line.set_weight("bold" if j == 0 else "normal")


# ---------------------------------------------------------------- static paths
def plot_static(grid, T, D, states, sel):
    fig = plt.figure(figsize=(12, 12 * grid.shape[0] / grid.shape[1] + 0.8), facecolor="white")
    ax = fig.add_axes([0.03, 0.03, 0.75, 0.9])
    draw_base(ax, grid)
    lw = float(np.clip(cell_points(fig, ax, grid) / 10.0, 1.0, 3.0))
    for k, i in enumerate(sel):
        off = (k - (len(sel) - 1) / 2) * min(0.5 / max(len(sel), 1), 0.06)
        xs, ys = D["x"][:, i] + 0.5 + off, D["y"][:, i] + 0.5 + off
        ax.plot(xs, ys, "-", color=color(i), lw=lw, alpha=0.8, label=f"robot {i}", zorder=2)
        ax.add_patch(Circle((xs[0], ys[0]), 0.33, fc="white", ec=color(i), lw=2, zorder=3))
        ax.add_patch(Rectangle((xs[-1] - 0.3, ys[-1] - 0.3), 0.6, 0.6, fc=color(i), ec="black", zorder=3))
        if states[-1][i] == "dead":
            for sx in (1, -1):
                ax.plot([xs[-1] - 0.3, xs[-1] + 0.3], [ys[-1] - 0.3 * sx, ys[-1] + 0.3 * sx],
                        color="black", lw=2.5, zorder=4)
    ax.set_title(f"Robot paths over {T - 1} steps   (○ start, ■ end, ✕ died)", fontsize=14)
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1), fontsize=9, frameon=False)
    return fig


# ---------------------------------------------------------------- main
def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--map", default=os.path.join(PROJECT, "output", "map.txt"))
    p.add_argument("--traj", default=os.path.join(PROJECT, "output", "trajectory.csv"))
    p.add_argument("--save", help="save instead of showing: .mp4 (needs ffmpeg) or .gif video, "
                                  ".png/.pdf with --still or --static")
    p.add_argument("--still", type=int, metavar="T", help="draw only step T (as a picture)")
    p.add_argument("--static", action="store_true", help="every robot's whole path in one picture")
    p.add_argument("--robots", type=int, nargs="+", help="only show these robot ids")
    p.add_argument("--start", type=int, default=0, help="first step to play")
    p.add_argument("--end", type=int, help="last step to play (default: the end of the run)")
    p.add_argument("--fps", type=float, default=3, help="simulation steps per second (default 3)")
    p.add_argument("--smooth", type=int, default=4, help="frames drawn per step (default 4; 1 = jump)")
    p.add_argument("--paused", action="store_true", help="start paused; step with the arrow keys")
    p.add_argument("--battery", type=float, help="battery capacity (default: the largest value in the run)")
    p.add_argument("--title", help="subtitle under the heading, e.g. 'LaCAM, swap on'")
    args = p.parse_args()

    for f in (args.map, args.traj):
        if not os.path.exists(f):
            sys.exit(f"missing {f} -- run ./build/warehouse_mapf first")
    grid = load_map(args.map)
    T, robot_ids, D, states = load_trajectory(args.traj)
    if robot_ids != list(range(len(robot_ids))):
        sys.exit("expected robot ids 0..n-1 in the trajectory")
    sel = list(range(len(robot_ids)))
    if args.robots:
        sel = [i for i in sel if i in set(args.robots)]
        if not sel:
            sys.exit(f"none of robots {args.robots} found (have 0..{len(robot_ids) - 1})")
    capacity = args.battery or max(float(D["battery"].max()), 1.0)
    start = int(np.clip(args.start, 0, T - 1))
    end = int(np.clip(args.end if args.end is not None else T - 1, start, T - 1))
    print(f"map {grid.shape[1]}x{grid.shape[0]}, {len(robot_ids)} robots, {T} steps")

    if args.static:
        fig = plot_static(grid, T, D, states, sel)
        if args.save:
            fig.savefig(args.save, dpi=150, facecolor="white", bbox_inches="tight")
            print("saved", args.save)
        else:
            plt.show()
        return None

    dash = Dashboard(grid, T, D, states, sel, capacity, args.title)
    if args.still is not None:
        dash.draw(args.still, 0.0)
        if args.save:
            dash.fig.savefig(args.save, dpi=DPI, facecolor="white")
            print("saved", args.save)
        else:
            plt.show()
        return None

    sub = max(1, args.smooth)
    if args.save:
        frames = [(k, j / sub) for k in range(start, end) for j in range(sub)] + [(end, 0.0)]
        ext = os.path.splitext(args.save)[1].lower()
        rate = args.fps * sub
        writer = (animation.PillowWriter(fps=rate) if ext == ".gif"
                  else animation.FFMpegWriter(fps=rate, bitrate=4500))
        print(f"saving {len(frames)} frames to {args.save} ...")
        with writer.saving(dash.fig, args.save, DPI):
            for k, s in frames:
                dash.draw(k, s)
                writer.grab_frame()
        print("saved", args.save)
        return None

    # Interactive window.
    state = {"k": start, "j": 0, "paused": args.paused}

    def frames():
        while True:
            yield state["k"], state["j"] / sub
            if not state["paused"]:
                state["j"] += 1
                if state["j"] >= sub:
                    state["j"] = 0
                    state["k"] = state["k"] + 1 if state["k"] < end else start

    def draw(frame):
        dash.draw(*frame)
        return []

    def on_key(event):
        if event.key == " ":
            state["paused"] = not state["paused"]
        elif event.key == "right":
            state["k"], state["j"] = min(end, state["k"] + 1), 0
        elif event.key == "left":
            state["k"], state["j"] = max(start, state["k"] - 1), 0
        elif event.key in ("up", "down"):
            args.fps = min(30, args.fps * 1.5) if event.key == "up" else max(0.5, args.fps / 1.5)
            anim.event_source.interval = 1000 / (args.fps * sub)
            print(f"{args.fps:.1f} steps/s")
        dash.draw(state["k"], state["j"] / sub)
        dash.fig.canvas.draw_idle()

    dash.fig.canvas.mpl_connect("key_press_event", on_key)
    anim = animation.FuncAnimation(dash.fig, draw, frames=frames, interval=1000 / (args.fps * sub),
                                   blit=False, cache_frame_data=False)
    plt.show()
    return anim


if __name__ == "__main__":
    main()
