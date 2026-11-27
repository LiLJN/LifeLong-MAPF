# warehouse_mapf: multi-robot warehouse starter (PIBT)

A small C++17 simulation for exploring multi-robot path planning. It sets up:

- A warehouse map: rows of shelves (`@`), 1-wide aisles, cross aisles, a wide free perimeter, and a 2x2 charging bay (`C`) in each corner.
- 10 robots by default. Each robot starts on its own charger and has its own ordered list of goal points (aisle cells next to shelves).
- Battery, in percent: a straight move costs 1% and a diagonal move 1.5%. Each robot counts the steps it waits, and every 4 waited steps cost 1%; steps spent on a charging station don't count. Charging adds 4% per step.
- Chargers are shared, with a queue per charger. Robots have no fixed charger. Before starting a goal, a robot checks its battery covers the goal and then the cheapest charge after it (moves plus expected waiting in a queue). If not, it queues at the charger where it can start charging soonest. Queued robots wait on a free cell near the bay, and the next robot moves in as soon as the previous one leaves. A queued robot switches chargers if another would free up clearly sooner, and a robot about to run out takes the turn of a robot ahead of it that has battery to spare.
- Because other robots can push it off its path, a robot also checks every step that it can still afford the cheapest charger. If not, it pauses its task and goes to charge. When its list is done, it charges if it is below 50%, then parks on a free charger or on an open cell away from the aisles.
- A robot whose battery reaches 0% dies, unless it has just arrived on its own charger. It stops for good and becomes an obstacle, and its remaining goals are lost. The fleet knows where it died: paths are re-planned around that cell, its charger goes to the next robot in the queue, and robots whose task, charger or waiting cell is now blocked or cut off choose again. `--kill ID@T` makes a robot break down on purpose, to test this. The report shows how many robots died, whether the survivors finished, and how many goals were lost.
- Two robots standing on each other's chargers swap them, and a robot heading to charge that is standing on a free charger takes it. This keeps a charging bay that is partly blocked by dead robots usable.
- Robots that need to charge get a higher planner priority than robots doing tasks. Robots moving into or out of a charging bay get a higher priority still, so they can get past robots charging there. A robot charging on an almost empty battery is never pushed.
- A PIBT planner, behind a `MAPFPlanner` interface so you can swap in LaCAM, prioritized A*, or CBS later.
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
| `--steps T` | step limit | 3000 |
| `--show N` | print the map every N steps | off |
| `--seed S` | random seed (goal lists and PIBT tie-breaks) | 1 |
| `--quiet` | hide per-event log lines | |

Coordinates are 0-indexed: `x` is the column, `y` is the row, and (0,0) is the top-left corner. Movement is 8-connected plus wait (`--connect 4` for 4-connected). A diagonal move is only allowed when both cells it cuts past are free of shelves, and every move takes one step. A straight move costs 1% battery and a diagonal move 1.5% (`SimParams::diagMoveCost`), so robots plan with those costs and only cut diagonally when it saves battery.

## Output

- `output/map.txt`: the map used. Edit it and pass it back with `--map`.
- `output/trajectory.csv`: one row per robot per step: `t,robot,x,y,goal_x,goal_y,state,battery,tasks_done`.
- Console: events (goal reached, charging), a final map, and a per-robot report.

## Code layout

```
include/grid.h          Grid, warehouse generator, text map loader, BFS distance table
include/mapf_planner.h  planner interface: step(current, goals, urgent) -> next
include/pibt.h          PIBT planner
src/pibt.cpp
include/simulator.h     robots, goal lists, battery, charging, safety check, logging
src/simulator.cpp
src/main.cpp            options, goal lists, wiring
examples/               a hand-written goal file, and the dead-end deadlock case
```

## Things to try

1. **Watch PIBT fail.** Run `./build/warehouse_mapf --map examples/deadend_map.txt --goals-file examples/deadend_goals.txt --steps 150`. You'll get the stall warnings from the dead-end corridor case.
2. **Add a second planner.** Subclass `MAPFPlanner` (for example `class LaCAM : public MAPFPlanner`), then swap it in at `main.cpp`, where `PIBT planner(...)` is built.
3. **Smarter task assignment.** Right now goal lists are fixed per robot. Try a shared task queue where the nearest idle robot takes the next task.
4. **Change the map.** Make wider aisles, one-way aisles, or dead-end shelving, and compare throughput (`goals reached / makespan`).
