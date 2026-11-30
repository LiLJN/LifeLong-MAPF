#!/usr/bin/env python3
"""Generate examples/big_warehouse.txt: a 64x48 warehouse for stress tests.

Layout (x = column, y = row; '@' shelf/wall, 'C' charger, '.' floor):

    +----------------------------------------------------------------+
    |CC        CC                                CC              CC  |  2-wide ring road all round
    |  +-------------------------+  door  +-------------------------+ |
    |  | A: dense shelving       |  ||    | B: pick aisles, closed  | |
    |  |  2-deep shelf rows,     |  ||    |    at one end (dead      | |
    |  |  1-wide aisles, cross   |  ||    |    ends), entered from   | |
    |  |  aisles every 7 cells   | wall   |    a 1-wide header aisle | |
    |CC|                         |  ||    |                          |CC|
    |  +-------------------------+ door   +-------------------------+ |
    |  | C: open staging area    |  ||    | D: pallet yard, scattered| |
    |  |    (few obstacles)      |  ||    |    obstacles             | |
    |  +-------------------------+  door  +-------------------------+ |
    |CC        CC                                CC              CC  |
    +----------------------------------------------------------------+

- A central wall (x = 31..32) splits west from east; it has three narrow
  doors (1 or 2 cells wide), so east-west traffic squeezes through them.
- A horizontal wall splits north zones from south ones, with a few doors.
- Chargers: one per ROBOTS_PER_CHARGER (6) robots, rounded up, on single
  cells scattered at random along the outer wall (the map's border, i.e. the
  outer lane of the ring road). No two chargers touch, so the ring road
  always stays passable. Without --robots, the old fixed layout is used:
  8 charging bays of 2x2 (32 chargers) on the ring road.
- Pickup (task) cells are the free cells next to a shelf, as on every map.

Everything is deterministic (fixed seed for the pallet yard), and the script
checks that every free cell and charger is reachable; any unreachable pocket is
filled in as shelf.

    python3 scripts/make_big_warehouse.py --robots 300            # -> examples/big_warehouse_r300.txt (50 chargers)
    python3 scripts/make_big_warehouse.py --robots 100 200 300 400 500
    python3 scripts/make_big_warehouse.py --robots 300 --charger-seed 2 --print
    python3 scripts/make_big_warehouse.py                         # old fixed 32-charger layout -> examples/big_warehouse.txt

The shelving and pallet yard are the same in every file (--seed); only the
chargers change with the robot count (and --charger-seed).
"""

import argparse
import math
import os
import random
from collections import deque

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
W, H = 64, 48
ROBOTS_PER_CHARGER = 6


def build(seed=7, bays=True):
    g = [["." for _ in range(W)] for _ in range(H)]

    def shelf(x0, y0, x1, y1):  # inclusive rectangle
        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                g[y][x] = "@"

    def floor(x0, y0, x1, y1):
        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                g[y][x] = "."

    # Interior: everything inside the 2-wide ring road (x 2..61, y 2..45).
    X0, X1, Y0, Y1 = 3, 60, 3, 44          # zones live in here, ring road outside
    MIDX0, MIDX1 = 31, 32                    # central wall
    MIDY = 23                                # north/south wall row

    # ---- walls with doors
    shelf(MIDX0, Y0, MIDX1, Y1)              # central wall
    for y0, y1 in ((8, 8), (MIDY - 1, MIDY + 1), (37, 38)):   # doors: 1, 3 and 2 cells tall
        floor(MIDX0, y0, MIDX1, y1)
    shelf(X0, MIDY, X1, MIDY)                # north/south wall
    for x0, x1 in ((10, 11), (24, 24), (40, 41), (54, 54)):    # doors: 2, 1, 2, 1 cells wide
        floor(x0, MIDY, x1, MIDY)
    floor(MIDX0, MIDY - 1, MIDX1, MIDY + 1)  # keep the central crossing open

    # ---- zone A (north-west): dense 2-deep shelf rows, 1-wide aisles, cross aisles every 7
    for y in range(Y0 + 1, MIDY - 1, 3):     # shelf rows at y, y+1; aisle at y+2
        for x in range(X0 + 1, MIDX0 - 1):
            if (x - (X0 + 1)) % 7 != 6:      # every 7th column is a cross aisle
                g[y][x] = "@"
                if y + 1 < MIDY - 1:
                    g[y + 1][x] = "@"

    # ---- zone B (north-east): vertical pick aisles closed at the bottom (dead ends),
    # entered from a 1-wide header aisle along the top of the zone.
    bx0, bx1 = MIDX1 + 2, X1 - 1
    header = Y0 + 1                           # header aisle row (kept free)
    shelf(bx0, header + 1, bx1, MIDY - 2)     # solid block, then carve the aisles
    for x in range(bx0 + 1, bx1, 3):          # 2-wide shelves between 1-wide aisles
        floor(x, header + 1, x, MIDY - 4)     # aisle from the header down; closed at its bottom end
    for x in range(bx0 + 7, bx1, 12):         # a few aisles run through: escape routes to the south
        floor(x, header + 1, x, MIDY - 2)

    # ---- zone C (south-west): open staging area with a few islands
    for cx, cy in ((8, 28), (16, 33), (24, 28), (9, 39), (22, 40)):
        shelf(cx, cy, cx + 2, cy + 1)

    # ---- zone D (south-east): pallet yard, scattered single and double obstacles
    rng = random.Random(seed)
    for _ in range(95):
        x = rng.randint(MIDX1 + 2, X1 - 1)
        y = rng.randint(MIDY + 2, Y1 - 1)
        g[y][x] = "@"
        if rng.random() < 0.35:
            dx, dy = rng.choice(((1, 0), (0, 1)))
            if x + dx <= X1 - 1 and y + dy <= Y1 - 1:
                g[y + dy][x + dx] = "@"

    if not bays:
        return g
    # ---- charging bays (2x2) on the ring road: corners, middle of each side
    bays = [(0, 0), (W - 2, 0), (0, H - 2), (W - 2, H - 2),
            (W // 2 - 1, 0), (W // 2 - 1, H - 2), (0, H // 2 - 1), (W - 2, H // 2 - 1)]
    for bx, by in bays:
        for dy in (0, 1):
            for dx in (0, 1):
                g[by + dy][bx + dx] = "C"
    return g


def border_cells():
    """The map's outer ring, in order going round (so neighbours in the list touch)."""
    ring = [(x, 0) for x in range(W)] + [(W - 1, y) for y in range(1, H)]
    ring += [(x, H - 1) for x in range(W - 2, -1, -1)] + [(0, y) for y in range(H - 2, 0, -1)]
    return ring


def scatter_chargers(g, count, seed):
    """Put `count` single-cell chargers at random free cells along the outer wall,
    no two touching (not even diagonally)."""
    rng = random.Random(seed)
    cells = [c for c in border_cells() if g[c[1]][c[0]] == "."]
    rng.shuffle(cells)
    placed = []
    for x, y in cells:
        if len(placed) == count:
            break
        if all(max(abs(x - px), abs(y - py)) > 1 for px, py in placed):
            placed.append((x, y))
            g[y][x] = "C"
    if len(placed) < count:
        # Random order leaves gaps: retry with an even spacing round the ring instead.
        for x, y in placed:
            g[y][x] = "."
        ring = [c for c in border_cells() if g[c[1]][c[0]] == "."]
        step = len(ring) / count
        if step < 2:
            raise SystemExit(f"{count} chargers do not fit along the wall without touching "
                             f"({len(ring)} border cells)")
        off = rng.random() * step
        placed = [ring[int(off + k * step) % len(ring)] for k in range(count)]
        for x, y in placed:
            g[y][x] = "C"
    return placed


def fix_connectivity(g):
    """Fill any free pocket not reachable from the ring road; return how many cells."""
    start = (2, 2)
    seen = {start}
    q = deque([start])
    while q:
        x, y = q.popleft()
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = x + dx, y + dy
            if 0 <= nx < W and 0 <= ny < H and g[ny][nx] != "@" and (nx, ny) not in seen:
                seen.add((nx, ny))
                q.append((nx, ny))
    filled = 0
    for y in range(H):
        for x in range(W):
            if g[y][x] != "@" and (x, y) not in seen:
                assert g[y][x] != "C", f"charger at {(x, y)} is unreachable"
                g[y][x] = "@"
                filled += 1
    return filled


def write(g, out, note):
    filled = fix_connectivity(g)
    text = "\n".join("".join(row) for row in g) + "\n"
    with open(out, "w") as f:
        f.write(text)
    cells = [c for row in g for c in row]
    free = cells.count(".")
    pickups = sum(1 for y in range(H) for x in range(W) if g[y][x] == "." and any(
        0 <= x + dx < W and 0 <= y + dy < H and g[y + dy][x + dx] == "@"
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))))
    print(f"wrote {os.path.relpath(out, ROOT)}: {W}x{H}, {free} free cells, {cells.count('@')} shelf/wall, "
          f"{cells.count('C')} chargers{note}, {pickups} pickup cells; filled {filled} unreachable cells")
    return text


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--robots", type=int, nargs="+",
                   help=f"fleet size(s): one map per size, with ceil(robots / {ROBOTS_PER_CHARGER}) chargers "
                        "scattered along the outer wall, written to examples/big_warehouse_r<N>.txt")
    p.add_argument("--out", help="output file (only with one --robots value, or none)")
    p.add_argument("--seed", type=int, default=7, help="pallet-yard layout seed")
    p.add_argument("--charger-seed", type=int, default=1, help="charger placement seed")
    p.add_argument("--print", action="store_true")
    args = p.parse_args()

    if not args.robots:
        text = write(build(args.seed), args.out or os.path.join(ROOT, "examples", "big_warehouse.txt"),
                     " (fixed 2x2 bays)")
        if args.print:
            print(text)
        return
    if args.out and len(args.robots) > 1:
        p.error("--out takes a single --robots value")
    for n in args.robots:
        g = build(args.seed, bays=False)
        k = math.ceil(n / ROBOTS_PER_CHARGER)
        scatter_chargers(g, k, args.charger_seed)
        out = args.out or os.path.join(ROOT, "examples", f"big_warehouse_r{n}.txt")
        text = write(g, out, f" (1 per {ROBOTS_PER_CHARGER} of {n} robots, along the outer wall)")
        if args.print:
            print(text)


if __name__ == "__main__":
    main()
