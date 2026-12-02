// Warehouse multi-robot simulation, starter version.
//
//   ./warehouse_mapf [--robots 10] [--goals 8] [--seed 1] [--steps 3000]
//                    [--width 32] [--height 20] [--map file.txt] [--goals-file goals.txt]
//                    [--battery 100] [--connect 8] [--kill ID@T ...] [--show N] [--quiet]
//                    [--planner pibt|lacam|cbs|ecbs] [--lacam-nodes N] [--ecbs-w W]
//                    [--cbs-window W] [--cbs-replan R] [--cbs-nodes N] [--cbs-time S]
//
// Outputs:
//   output/map.txt         the map used (edit it and pass back with --map)
//   output/trajectory.csv  one row per robot per timestep
//   (in another folder with --out DIR)

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "cbs.h"
#include "grid.h"
#include "lacam.h"
#include "pibt.h"
#include "simulator.h"

namespace {

struct Options {
    int robots = 10;
    int goalsPerRobot = 8;
    unsigned seed = 1;
    int width = 32;
    int height = 20;
    std::string mapPath;
    std::string goalsPath;
    int connect = 8;  // 4 or 8-connected moves
    std::string planner = "pibt";
    int lacamNodes = 1000;
    bool swap = true;  // PIBT swap rule (PIBT and LaCAM)
    std::string outDir = "output";  // where map.txt and trajectory.csv go
    bool randomBattery = false;  // random start battery, always enough to reach the nearest charger
    std::string spawn = "chargers";  // chargers: robot i starts on charger i; random: random free cells
    CBSParams cbs;
    double ecbsW = 1.2;  // ECBS suboptimality factor
    SimParams sim;
};

void usage() {
    std::puts(
        "usage: warehouse_mapf [--robots N] [--goals K] [--seed S] [--steps T]\n"
        "                      [--width W] [--height H] [--map FILE] [--goals-file FILE]\n"
        "                      [--battery B] [--charge-rate R] [--no-battery] [--connect 4|8] [--kill ID@T] [--show N] [--quiet]\n"
        "                      [--planner pibt|lacam|cbs|ecbs] [--lacam-nodes N] [--no-swap] [--out DIR]\n"
        "                      [--spawn chargers|random] [--lifelong] [--random-battery]\n"
        "                      [--cbs-window W] [--cbs-replan R] [--cbs-nodes N] [--cbs-time S]\n"
        "  --kill ID@T   robot ID breaks down at step T (repeatable), to test the planner\n"
        "                around a dead robot\n"
        "  --planner     pibt (default), lacam (search on top of PIBT; gets out of dead ends),\n"
        "                cbs (windowed CBS, battery-aware A*, prioritized fallback), or ecbs\n"
        "                (the same CBS with focal search at both levels, bounded suboptimal)\n"
        "  --lacam-nodes node limit per LaCAM search (default 1000)\n"
        "  --no-swap     turn off the PIBT swap rule (PIBT and LaCAM), for comparison\n"
        "  --out DIR     write map.txt and trajectory.csv to DIR (default output)\n"
        "  --spawn S     chargers (default: robot i starts on charger i, so at most one robot\n"
        "                per charger) or random (distinct random free cells, any number of robots;\n"
        "                the same cells for every planner with the same --seed)\n"
        "  --charge-rate R  battery gained per step on a charger (default 4)\n"
        "  --no-battery  moving and waiting use no battery: nobody charges or dies\n"
        "                (pure MAPF, e.g. to measure planning speed alone)\n"
        "  --random-battery  each robot starts with a random battery, uniform between (cost of\n"
        "                its cheapest route to the nearest charger + returnReserve) and full;\n"
        "                the same levels for every planner with the same --seed\n"
        "  --lifelong    endless random tasks instead of fixed goal lists; runs exactly --steps\n"
        "                steps and reports goals completed (same task sequence for every planner)\n"
        "  --cbs-window  steps in which CBS resolves conflicts (default 10)\n"
        "  --cbs-replan  CBS replans at least every this many steps (default 5)\n"
        "  --cbs-nodes   CBS high-level node limit per replan (default 400)\n"
        "  --cbs-time    CBS time limit per replan in seconds (default 2)\n"
        "  --ecbs-w      ECBS suboptimality factor (default 1.2; paths cost at most w x optimal)");
}

Options parseArgs(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        auto val = [&]() -> const char* {
            if (i + 1 >= argc) { usage(); std::exit(1); }
            return argv[++i];
        };
        if (a == "--robots") o.robots = std::atoi(val());
        else if (a == "--goals") o.goalsPerRobot = std::atoi(val());
        else if (a == "--seed") o.seed = static_cast<unsigned>(std::atoi(val()));
        else if (a == "--steps") o.sim.maxSteps = std::atoi(val());
        else if (a == "--width") o.width = std::atoi(val());
        else if (a == "--height") o.height = std::atoi(val());
        else if (a == "--map") o.mapPath = val();
        else if (a == "--goals-file") o.goalsPath = val();
        else if (a == "--battery") o.sim.batteryCapacity = std::atof(val());
        else if (a == "--charge-rate") o.sim.chargeRate = std::atof(val());
        else if (a == "--no-battery") { o.sim.drain = false; o.sim.batteryCapacity = 1e6; }
        else if (a == "--connect") {
            o.connect = std::atoi(val());
            if (o.connect != 4 && o.connect != 8) { usage(); std::exit(1); }
        }
        else if (a == "--kill") {
            const std::string v = val();
            const auto at = v.find('@');
            if (at == std::string::npos) { usage(); std::exit(1); }
            o.sim.kills.push_back({std::atoi(v.substr(0, at).c_str()), std::atoi(v.substr(at + 1).c_str())});
        }
        else if (a == "--planner") {
            o.planner = val();
            if (o.planner != "pibt" && o.planner != "lacam" && o.planner != "cbs" && o.planner != "ecbs") { usage(); std::exit(1); }
        }
        else if (a == "--lacam-nodes") o.lacamNodes = std::atoi(val());
        else if (a == "--no-swap") o.swap = false;
        else if (a == "--out") o.outDir = val();
        else if (a == "--spawn") {
            o.spawn = val();
            if (o.spawn != "chargers" && o.spawn != "random") { usage(); std::exit(1); }
        }
        else if (a == "--lifelong") o.sim.lifelong = true;
        else if (a == "--random-battery") o.randomBattery = true;
        else if (a == "--cbs-window") o.cbs.window = std::atoi(val());
        else if (a == "--cbs-replan") o.cbs.replanEvery = std::atoi(val());
        else if (a == "--cbs-nodes") o.cbs.maxNodes = std::atoi(val());
        else if (a == "--cbs-time") o.cbs.timeLimit = std::atof(val());
        else if (a == "--ecbs-w") o.ecbsW = std::atof(val());
        else if (a == "--show") o.sim.showEvery = std::atoi(val());
        else if (a == "--quiet") o.sim.verbose = false;
        else { usage(); std::exit(a == "--help" || a == "-h" ? 0 : 1); }
    }
    return o;
}

// Each robot gets its own ordered list of goal points, drawn from the pickup
// cells (aisle cells next to a shelf). Replace this with your own task source.
std::vector<std::vector<int>> makeGoalLists(const Grid& grid, int robots, int perRobot, unsigned seed) {
    std::mt19937 rng(seed * 7919u + 17u);
    std::uniform_int_distribution<size_t> pick(0, grid.pickups.size() - 1);
    std::vector<std::vector<int>> lists(robots);
    for (auto& l : lists) {
        while (static_cast<int>(l.size()) < perRobot) {
            const int g = grid.pickups[pick(rng)];
            if (grid.pickups.size() > 1 && !l.empty() && l.back() == g) continue;  // no repeats in a row
            l.push_back(g);
        }
    }
    return lists;
}

// Goal file: one line per robot, goal points as "x,y" separated by spaces.
// Blank lines and lines starting with '#' are ignored. Example:
//   # robot 0
//   5,2 14,8 26,14
//   # robot 1
//   20,5 3,11
std::vector<std::vector<int>> loadGoalLists(const Grid& grid, const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open goals file: " + path);
    std::vector<std::vector<int>> lists;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#' || line.find_first_not_of(" \t\r") == std::string::npos) continue;
        std::istringstream ss(line);
        std::vector<int> l;
        int x, y;
        char comma;
        while (ss >> x >> comma >> y) {
            if (!grid.inBounds(x, y) || !grid.passable(grid.index(x, y)))
                throw std::runtime_error("goal (" + std::to_string(x) + "," + std::to_string(y) +
                                         ") is outside the map or on a shelf");
            l.push_back(grid.index(x, y));
        }
        lists.push_back(l);
    }
    return lists;
}

}  // namespace

int main(int argc, char** argv) {
    Options opt = parseArgs(argc, argv);
    opt.sim.csvPath = opt.outDir + "/trajectory.csv";

    Grid grid;
    std::vector<std::vector<int>> lists;
    try {
        grid = opt.mapPath.empty() ? makeWarehouse(opt.width, opt.height) : loadGrid(opt.mapPath);
        if (opt.connect != grid.connectivity) {
            grid.connectivity = opt.connect;
            grid.finalize();
        }
        if (!opt.goalsPath.empty()) {
            lists = loadGoalLists(grid, opt.goalsPath);
            opt.robots = static_cast<int>(lists.size());  // one robot per line
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
    if (opt.sim.lifelong && !opt.goalsPath.empty()) {
        std::fprintf(stderr, "error: --lifelong makes its own tasks; drop --goals-file\n");
        return 1;
    }
    if (opt.spawn == "chargers" && static_cast<int>(grid.chargers.size()) < opt.robots) {
        std::fprintf(stderr, "error: %d robots but only %zu charging stations to start on "
                             "(use --spawn random for more robots than chargers)\n",
                     opt.robots, grid.chargers.size());
        return 1;
    }
    // Start cells. Random spawn: distinct free cells that are not chargers, from a
    // stream that depends only on the seed, so every planner starts the same.
    std::vector<int> starts;
    if (opt.spawn == "random") {
        std::vector<int> cells;
        for (int id = 0; id < grid.size(); ++id)
            if (grid.cells[id] == Cell::Free) cells.push_back(id);
        if (static_cast<int>(cells.size()) < opt.robots) {
            std::fprintf(stderr, "error: %d robots but only %zu free cells\n", opt.robots, cells.size());
            return 1;
        }
        std::mt19937 spawnRng(opt.seed * 2654435761u + 12345u);
        std::shuffle(cells.begin(), cells.end(), spawnRng);
        starts.assign(cells.begin(), cells.begin() + opt.robots);
    } else {
        starts.assign(grid.chargers.begin(), grid.chargers.begin() + opt.robots);
    }
    opt.sim.taskSeed = opt.seed;
    if (lists.empty() && grid.pickups.empty()) {
        std::fprintf(stderr, "error: map has no pickup cells (free cells next to a shelf)\n");
        return 1;
    }

    std::printf("map %dx%d, %zu chargers, %zu pickup cells, %d robots, seed %u\n",
                grid.width, grid.height, grid.chargers.size(), grid.pickups.size(),
                opt.robots, opt.seed);

    DistanceTable dist(grid, opt.sim.diagMoveCost / opt.sim.moveCost);
    std::unique_ptr<MAPFPlanner> planner;
    if (opt.planner == "lacam") {
        planner = std::make_unique<LaCAM>(grid, dist, opt.robots, opt.seed, opt.lacamNodes, opt.swap);
    } else if (opt.planner == "cbs" || opt.planner == "ecbs") {
        if (opt.planner == "ecbs") opt.cbs.w = opt.ecbsW;
        opt.cbs.waitCost = opt.sim.waitCost / opt.sim.waitStepsPerCost / opt.sim.moveCost;
        planner = std::make_unique<CBS>(grid, dist, opt.robots, opt.seed, opt.cbs);
    }
    else planner = std::make_unique<PIBT>(grid, dist, opt.robots, opt.seed, opt.swap);
    Simulator sim(grid, dist, *planner, opt.sim);

    // Start batteries. Random: uniform between what the robot needs to reach its
    // nearest charger (cheapest route, plus the usual return reserve) and full,
    // from a stream that depends only on the seed.
    std::vector<double> startBattery(opt.robots, -1.0);
    if (opt.randomBattery) {
        std::mt19937 batRng(opt.seed * 40503u + 977u);
        double lo = 1e9, hi = 0, sum = 0;
        for (int i = 0; i < opt.robots; ++i) {
            double trip = DistanceTable::kInf;
            for (int c : grid.chargers) trip = std::min(trip, dist.cost(c, starts[i]));
            const double need = std::min(opt.sim.batteryCapacity,
                                         trip * opt.sim.moveCost + opt.sim.returnReserve);
            std::uniform_real_distribution<double> u(need, opt.sim.batteryCapacity);
            startBattery[i] = std::round(u(batRng) * 2.0) / 2.0;  // to 0.5%
            startBattery[i] = std::max(startBattery[i], need);
            lo = std::min(lo, startBattery[i]);
            hi = std::max(hi, startBattery[i]);
            sum += startBattery[i];
        }
        std::printf("random start battery: %.1f to %.1f, mean %.1f\n", lo, hi, sum / opt.robots);
    }
    if (opt.sim.lifelong) lists.assign(opt.robots, {});  // tasks are drawn as the run goes
    else if (lists.empty()) lists = makeGoalLists(grid, opt.robots, opt.goalsPerRobot, opt.seed);
    for (int i = 0; i < opt.robots; ++i) {
        const int start = starts[i];  // it charges at whichever charger suits it, not necessarily this one
        sim.addRobot(start, lists[i], startBattery[i]);
        std::printf("robot %d  start (%d,%d)  battery %.1f  goals:", i, grid.xOf(start), grid.yOf(start),
                    startBattery[i] < 0 ? opt.sim.batteryCapacity : startBattery[i]);
        if (opt.sim.lifelong) std::printf(" endless random tasks");
        for (int g : lists[i]) std::printf(" (%d,%d)", grid.xOf(g), grid.yOf(g));
        std::printf("\n");
    }
    std::printf("\n");

    std::filesystem::create_directories(opt.outDir);
    grid.save(opt.outDir + "/map.txt");

    sim.printMap(std::cout);
    const bool ok = sim.run();
    sim.printMap(std::cout);
    sim.printReport(std::cout);
    if (!planner->stats().empty()) std::printf("%s\n", planner->stats().c_str());
    std::printf("\ntrajectory written to %s\n", opt.sim.csvPath.c_str());
    return ok ? 0 : 2;
}
