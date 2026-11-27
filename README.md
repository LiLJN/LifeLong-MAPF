# warehouse_mapf: multi-robot warehouse starter (PIBT)

A small C++17 simulation for exploring multi-robot path planning. It sets up:

- A warehouse map: rows of shelves (`@`), 1-wide aisles, cross aisles, a wide free perimeter, and a 2x2 charging bay (`C`) in each corner.
- 10 robots by default. Each robot starts on its own charger and has its own ordered list of goal points (aisle cells next to shelves).
- Battery, in percent: a move costs 1%. Each robot counts the steps it waits, and every 4 waited steps cost 1%; steps spent on a charging station don't count. Charging adds 4% per step.
- Chargers are shared, with a queue per charger. Robots have no fixed charger. Before starting a goal, a robot checks its battery covers the goal and then the cheapest charge after it (moves plus expected waiting in a queue). If not, it queues at the charger where it can start charging soonest. Queued robots wait on a free cell near the bay, and the next robot moves in as soon as the previous one leaves. A queued robot switches chargers if another would free up clearly sooner, and a robot about to run out takes the turn of a robot ahead of it that has battery to spare.
- Because other robots can push it off its path, a robot also checks every step that it can still afford the cheapest charger. If not, it pauses its task and goes to charge. When its list is done, it charges if it is below 50%, then parks on a free charger or on an open cell away from the aisles.
- Robots that need to charge get a higher planner priority than robots doing tasks. Robots moving into or out of a charging bay get a higher priority still, so they can get past robots charging there. A robot charging on an almost empty battery is never pushed.
- A PIBT planner, behind a `MAPFPlanner` interface so you can swap in LaCAM, prioritized A*, or CBS later.
- An independent safety check every step: no robot jumps or enters a shelf, no two robots share a cell, and no two robots swap. Also a stall detector that flags possible deadlocks.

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
| `--battery B` | battery capacity (a move costs 1) | 100 |
| `--steps T` | step limit | 3000 |
| `--show N` | print the map every N steps | off |
| `--seed S` | random seed (goal lists and PIBT tie-breaks) | 1 |
| `--quiet` | hide per-event log lines | |

Coordinates are 0-indexed: `x` is the column, `y` is the row, and (0,0) is the top-left corner. Movement is 4-connected plus wait.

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
