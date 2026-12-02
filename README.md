# warehouse_mapf: multi-robot warehouse starter (PIBT)

A small C++17 simulation for exploring multi-robot path planning. It sets up:

- A warehouse map: rows of shelves (`@`), 1-wide aisles, cross aisles, a wide free perimeter, and a 2x2 charging bay (`C`) in each corner.
- 10 robots by default. Each robot starts on its own charger and has its own ordered list of goal points (aisle cells next to shelves).
- Battery, in percent: a straight move costs 1% and a diagonal move 1.5%. Each robot counts the steps it waits, and every 4 waited steps cost 1%; steps spent on a charging station don't count. Charging adds 4% per step.
- Chargers are shared, with a queue per charger. Robots have no fixed charger. Before starting a goal, a robot checks its battery covers the goal and then the cheapest charge after it (moves plus expected waiting in a queue). If not, it queues at the charger where it can start charging soonest. Queued robots wait on a free cell near the bay, and the next robot moves in as soon as the previous one leaves. A queued robot switches chargers if another would free up clearly sooner, and a robot about to run out takes the turn of a robot ahead of it that has battery to spare.
- A task the estimate says is in range but the robot keeps turning back from (3 times, `maxTaskAborts`) is skipped, so a robot doesn't shuttle between a charger and a borderline task forever.
- Because other robots can push it off its path, a robot also checks every step that it can still afford the cheapest charger. If not, it pauses its task and goes to charge. When its list is done, it charges if it is below 50%, then parks on a free charger or on an open cell away from the aisles.
- A robot whose battery reaches 0% dies, unless it has just arrived on its own charger. It stops for good and becomes an obstacle, and its remaining goals are lost. The fleet knows where it died: paths are re-planned around that cell, its charger goes to the next robot in the queue, and robots whose task, charger or waiting cell is now blocked or cut off choose again. `--kill ID@T` makes a robot break down on purpose, to test this. The report shows how many robots died, whether the survivors finished, and how many goals were lost.
- Two robots standing on each other's chargers swap them, and a robot heading to charge that is standing on a free charger takes it. This keeps a charging bay that is partly blocked by dead robots usable.
- Robots that need to charge get a higher planner priority than robots doing tasks. Robots moving into or out of a charging bay get a higher priority still, so they can get past robots charging there. A robot charging on an almost empty battery is never pushed.
- Three planners behind a `MAPFPlanner` interface, chosen with `--planner`:
  - `pibt` (default): PIBT, one greedy step at a time, with the swap rule from Okumura's "Engineering LaCAM*" (2024): when two robots meet head-on in a corridor or dead end (or one is parked on its goal in the way), the outer one backs out and pulls the other along until they reach a cell where they can trade places. Without it (`--no-swap`), PIBT can wait forever in a dead end. The rule is adapted to only fire for head-on or parked robots; the paper's version also fired for robots heading the same way, which made them bob back and forth in aisles.
  - `lacam`: LaCAM, a search over whole configurations that uses PIBT (with the swap rule) to generate each next configuration. It acts like PIBT until PIBT gets stuck, then tries the moves PIBT would never pick, so it gets robots out of dead ends. Each step it plans to the current goals and follows that plan until a goal changes. If a search hits `--lacam-nodes` without reaching every goal, it takes a step toward the best configuration it found.
  - `cbs`: windowed Conflict-Based Search, ported from the team's `cbs.py`. The low level is a space-time A* whose path cost is battery (straight 1, diagonal 1.5, wait 0.25) and which prunes paths the battery can't cover. The high level resolves vertex conflicts and same-midpoint moves (swaps, crossing diagonals) inside a `--cbs-window`-step window. It replans every `--cbs-replan` steps or when a goal changes, and falls back to prioritized planning if CBS hits its node or time limit. A safety layer makes a robot wait if a move would still collide. Because only the window is checked, CBS is short-sighted: if waiting through the window is cheaper than backing out, it waits. With the default 10-step window, a robot in the dead-end example waits until it runs low on battery; with `--cbs-window 30` CBS solves it in 22 steps.
  - `ecbs`: the same windowed CBS as `cbs` (same window, replanning, node/time limits, battery-aware low level and prioritized fallback), made bounded-suboptimal with focal search (Barer et al. 2014). Low level: among states with f ≤ w·f_min, expand the one whose partial path conflicts with the fewest other robots. High level: among constraint-tree nodes with cost ≤ w·LB (LB = sum of the robots' lower bounds), expand the one with the fewest conflicting pairs. Plans cost at most w × optimal; `--ecbs-w` sets w (default 1.2). On the big warehouse the search finishes far more often than CBS's (98% of replans at 100 robots against 4%), at a higher cost per node.
- An independent safety check every step: no robot jumps or enters a shelf, no two robots share a cell, no two robots swap, and no two diagonal moves cross inside the same 2x2 square. Also a stall detector that flags possible deadlocks.

## Build and run

```bash
cmake -S . -B build && cmake --build build
./build/warehouse_mapf                       # 10 robots, 8 random goals each
./build/warehouse_mapf --show 10             # print the map every 10 steps
./build/warehouse_mapf --robots 16 --goals 20 --seed 3 --quiet
./build/warehouse_mapf --goals-file examples/warehouse_goals.txt
```

Without CMake: `g++ -std=c++17 -O2 -Iinclude src/*.cpp -o warehouse_mapf`

| Option | Meaning | Default |
|---|---|---|
| `--robots N` | number of robots (needs at least N chargers) | 10 |
| `--goals K` | random goals per robot | 8 |
| `--goals-file F` | hand-written goal lists, one line per robot: `x,y x,y ...` | random |
| `--map F` | load a text map (`@` shelf, `C` charger, `.` free) | generated |
| `--width W --height H` | size of the generated warehouse | 32 x 20 |
| `--battery B` | battery capacity (a straight move costs 1, a diagonal 1.5) | 100 |
| `--connect 4\|8` | 4-connected or 8-connected moves | 8 |
| `--kill ID@T` | robot ID breaks down at step T (repeatable), to test planning around a dead robot | none |
| `--planner P` | `pibt`, `lacam`, `cbs` or `ecbs` | pibt |
| `--lacam-nodes N` | node limit per LaCAM search (higher = tries harder, slower) | 1000 |
| `--no-swap` | turn off the PIBT swap rule (in `pibt` and `lacam`), for comparison | swap on |
| `--cbs-window W` | steps in which CBS resolves conflicts | 10 |
| `--cbs-replan R` | CBS replans at least every R steps | 5 |
| `--cbs-nodes N` / `--cbs-time S` | CBS node and time limit per replan, then prioritized fallback | 400 / 2 |
| `--ecbs-w W` | ECBS suboptimality factor (plans cost at most W × optimal) | 1.2 |
| `--spawn S` | `chargers` (robot i starts on charger i, at most one robot per charger) or `random` (distinct random free cells, any number of robots, same cells for every planner with the same seed) | chargers |
| `--random-battery` | each robot starts with a random battery, uniform between (cheapest route to its nearest charger + the 10% return reserve) and full; same levels for every planner with the same seed | full |
| `--charge-rate R` | battery gained per step on a charger | 4 |
| `--no-battery` | moving and waiting use no battery, so nobody charges or dies (pure lifelong MAPF, for measuring planning speed alone) | off |
| `--lifelong` | endless random tasks instead of fixed goal lists; runs exactly `--steps` steps and reports goals completed (same task stream per robot for every planner) | off |
| `--steps T` | step limit | 3000 |
| `--show N` | print the map every N steps | off |
| `--seed S` | random seed (goal lists and PIBT tie-breaks) | 1 |
| `--quiet` | hide per-event log lines | |

Coordinates are 0-indexed: `x` is the column, `y` is the row, and (0,0) is the top-left corner. Movement is 8-connected plus wait (`--connect 4` for 4-connected). A diagonal move is only allowed when both cells it cuts past are free of shelves, and every move takes one step. A straight move costs 1% battery and a diagonal move 1.5% (`SimParams::diagMoveCost`), so robots plan with those costs and only cut diagonally when it saves battery.

## Output

- `output/map.txt`: the map used. Edit it and pass it back with `--map`.
- `output/trajectory.csv`: one row per robot per step: `t,robot,x,y,goal_x,goal_y,state,battery,tasks_done`.
- Console: events (goal reached, charging), a final map, and a per-robot report.

## Run one planner on one map

`scripts/run_planner.sh <pibt|lacam|cbs|ecbs> <map file or "warehouse"> [simulator options]` builds if needed, runs, and keeps the result in `output/<map>_<algorithm>/` (`map.txt`, `trajectory.csv`, `log.txt`, `command.txt`). A goal file named like the map (`deadend_map.txt` → `deadend_goals.txt`) is used automatically. `--name NAME` picks the folder name, `--view` opens the visualizer afterwards.

```bash
scripts/run_planner.sh lacam examples/scattered_map.txt --robots 16 --goals 12 --seed 1
scripts/run_planner.sh pibt examples/deadend_map.txt --no-swap --name deadend_plain_pibt --view
```

The simulator itself takes `--out DIR` to write somewhere other than `output/`.

`scripts/visualize.sh [RUN] [options]` opens a run in the visualizer: `RUN` is a folder name under `output/` (or a path; nothing = the latest run). `--list` lists the runs; `--video`, `--gif`, `--png T` and `--paths` save into the run's folder instead of opening a window; other options (`--start`, `--end`, `--robots`, `--fps`, `--paused`) go to the visualizer.

```bash
scripts/visualize.sh scattered_lacam --robots 7 9 --start 30 --end 60
scripts/visualize.sh deadend_lacam --video
```

`scripts/run_and_view.sh` does both: it runs the planner, then opens the result. Options before `--` go to the run, options after it to the visualizer:

```bash
scripts/run_and_view.sh lacam examples/deadend_map.txt
scripts/run_and_view.sh lacam examples/scattered_map.txt --robots 16 --goals 12 -- --robots 7 9 --start 30 --end 60
```

## Benchmarks

- `scripts/compare_planners.py`: fixed goal lists (e.g. 16 robots x 10 goals), steps until every goal is reached and planning time, over several seeds.
- `scripts/lifelong_benchmark.py`: lifelong throughput. Random spawn, endless random tasks, 1000 steps, for 10/20/30/40/50 robots (16 chargers), PIBT / LaCAM / CBS, over several seeds; goals completed, deaths, stalls and planning time. Writes `output/lifelong_<map>/summary.md`, `results.csv`, `goals.png` and `planning_time.png`.

```bash
python3 scripts/lifelong_benchmark.py --seeds 1-10
python3 scripts/lifelong_benchmark.py --random-battery --tag random_battery   # -> output/lifelong_scattered_random_battery/
python3 scripts/lifelong_benchmark.py --map examples/big_warehouse.txt --robots 100 200 300 400 500 --extra="--no-battery" --tag speed_nobattery
python3 scripts/lifelong_benchmark.py --map examples/big_warehouse.txt --robots 25 50 100 150 --seeds 1-3   # stress test
python3 scripts/lifelong_benchmark.py --map "examples/big_warehouse_r{robots}.txt" --robots 100 200 300 400 500   # 1 charger per 6 robots
python3 scripts/lifelong_benchmark.py --map examples/structured_warehouse.txt --planners pibt pibt-noswap lacam cbs ecbs
```

## Visualize

`visualization/visualize.py` shows a run as a dashboard (same look as the team's CBS visualizer): the map with each robot's battery ring, goal tile, fading trail and shortest route to its goal, plus battery bars, live counts and a "What just happened" feed. Install once with `pip3 install -r visualization/requirements.txt`.

```bash
python3 visualization/visualize.py                          # last run, in a window (space, arrows)
python3 visualization/visualize.py --start 30 --end 60      # only part of the run
python3 visualization/visualize.py --robots 7 9 --fps 2     # only some robots, slower
python3 visualization/visualize.py --save run.mp4           # video (.mp4 needs ffmpeg; or .gif)
python3 visualization/visualize.py --still 40 --save t40.png
python3 visualization/visualize.py --static --save paths.png
python3 visualization/visualize.py --map output/x/map.txt --traj output/x/trajectory.csv
```

## Code layout

```
include/grid.h          Grid, warehouse generator, text map loader, BFS distance table
include/mapf_planner.h  planner interface: step(current, goals, urgent) -> next
include/pibt_swap.h     PIBT swap rule (used by PIBT and LaCAM)
include/pibt.h          PIBT planner
src/pibt.cpp
include/lacam.h         LaCAM planner (search on top of PIBT)
src/lacam.cpp
include/cbs.h           windowed CBS planner with prioritized fallback; ECBS when w > 1
src/cbs.cpp
include/simulator.h     robots, goal lists, battery, charging, safety check, logging
src/simulator.cpp
src/main.cpp            options, goal lists, wiring
examples/big_warehouse.txt  64x48 stress-test map (made by scripts/make_big_warehouse.py):
                        dense shelving, dead-end pick aisles, a pallet yard and an open area,
                        joined through narrow doors; chargers edited by hand (24)
examples/big_warehouse_r<N>.txt  the same layout with ceil(N/6) single-cell chargers scattered
                        at random along the outer wall, none touching
                        (scripts/make_big_warehouse.py --robots 100 200 300 400 500)
examples/               a hand-written goal file, the dead-end deadlock case, and
                        scattered_map.txt (30x30 scattered obstacles, 2x2 charger bay
                        in each corner, a 1-wide dead-end passage at x=20, y=12-14)
```

## Things to try

1. **Dead end: PIBT vs LaCAM.** Run `./build/warehouse_mapf --map examples/deadend_map.txt --goals-file examples/deadend_goals.txt`, then again with `--planner lacam`. Both get both robots to their goals; add `--no-swap` to see plain PIBT loop in the corridor.
2. **Compare planners on the scattered map.** `./build/warehouse_mapf --map examples/scattered_map.txt --robots 16 --goals 12 --planner cbs` (or `pibt`, `lacam`, `ecbs`). Use `--battery 100` or more: with 60, tasks far from every charger are skipped.
3. **Add another planner.** Subclass `MAPFPlanner` (as `PIBT` and `LaCAM` do) and add it to the `--planner` choice in `main.cpp`.
4. **Smarter task assignment.** Right now goal lists are fixed per robot. Try a shared task queue where the nearest idle robot takes the next task.
5. **Change the map.** Make wider aisles, one-way aisles, or dead-end shelving, and compare throughput (`goals reached / makespan`).
