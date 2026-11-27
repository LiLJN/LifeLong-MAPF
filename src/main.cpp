// Warehouse multi-robot simulation, starter version.
//
//   ./warehouse_mapf [--robots 10] [--goals 8] [--seed 1] [--steps 3000]
//                    [--width 32] [--height 20] [--map file.txt] [--goals-file goals.txt]
//                    [--battery 100] [--connect 8] [--kill ID@T ...] [--show N] [--quiet]
//
// Outputs:
//   output/map.txt         the map used (edit it and pass back with --map)
//   output/trajectory.csv  one row per robot per timestep

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "grid.h"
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
    SimParams sim;
};

void usage() {
    std::puts(
        "usage: warehouse_mapf [--robots N] [--goals K] [--seed S] [--steps T]\n"
        "                      [--width W] [--height H] [--map FILE] [--goals-file FILE]\n"
        "                      [--battery B] [--connect 4|8] [--kill ID@T] [--show N] [--quiet]\n"
        "  --kill ID@T   robot ID breaks down at step T (repeatable), to test the planner\n"
        "                around a dead robot");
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
    if (static_cast<int>(grid.chargers.size()) < opt.robots) {
        std::fprintf(stderr, "error: %d robots but only %zu charging stations\n",
                     opt.robots, grid.chargers.size());
        return 1;
    }
    if (lists.empty() && grid.pickups.empty()) {
        std::fprintf(stderr, "error: map has no pickup cells (free cells next to a shelf)\n");
        return 1;
    }

    std::printf("map %dx%d, %zu chargers, %zu pickup cells, %d robots, seed %u\n",
                grid.width, grid.height, grid.chargers.size(), grid.pickups.size(),
                opt.robots, opt.seed);

    DistanceTable dist(grid, opt.sim.diagMoveCost / opt.sim.moveCost);
    PIBT planner(grid, dist, opt.robots, opt.seed);
    Simulator sim(grid, dist, planner, opt.sim);

    if (lists.empty()) lists = makeGoalLists(grid, opt.robots, opt.goalsPerRobot, opt.seed);
    for (int i = 0; i < opt.robots; ++i) {
        const int start = grid.chargers[i];  // robot i starts here; it charges at whichever charger is closest
        sim.addRobot(start, lists[i]);
        std::printf("robot %d  start (%d,%d)  goals:", i, grid.xOf(start), grid.yOf(start));
        for (int g : lists[i]) std::printf(" (%d,%d)", grid.xOf(g), grid.yOf(g));
        std::printf("\n");
    }
    std::printf("\n");

    std::filesystem::create_directories("output");
    grid.save("output/map.txt");

    sim.printMap(std::cout);
    const bool ok = sim.run();
    sim.printMap(std::cout);
    sim.printReport(std::cout);
    std::printf("\ntrajectory written to %s\n", opt.sim.csvPath.c_str());
    return ok ? 0 : 2;
}
