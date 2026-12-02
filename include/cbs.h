#pragma once
// Windowed Conflict-Based Search (CBS) with a battery-aware space-time A* low
// level, run as a rolling-horizon lifelong planner. Ported from the team's
// cbs.py / sim.py (CBS_battery_lifelong_MAPF), adapted to this simulator.
//
// Path cost = battery used: straight move 1, diagonal move diagCost (1.5 here),
// wait `waitCost` per step (0.25 = 1% per 4 waited steps). As in cbs.py, every
// wait costs the same, even on a charger (where it really costs nothing): a free
// wait would let a robot sit on a charger for the whole window at zero cost and
// never leave. Since cost is (at least) the battery drain, the low level prunes
// any node whose g + h exceeds the robot's battery. If no path fits in the battery at all, it plans
// the cheapest path anyway (the robot may still make it, e.g. by charging).
//
// Conflicts, checked only inside the planning window (the next `window` steps):
//   vertex   two robots in the same cell at the same step
//   move     two moves with the same midpoint in the same step; this covers
//            head-on swaps and diagonal moves crossing in a 2x2 square
// A move conflict is resolved with a midpoint constraint: in each child one
// robot may not make any move with that midpoint at that step.
//
// Low level: space-time A* over (cell, t). Past the last constraint time
// nothing can block the robot, so the rest of its path is the static shortest
// path and the search stops there.
//
// High level: best-first CBS on total cost, up to `maxNodes` expansions or
// `timeLimit` seconds. If it gives up, prioritized planning is used instead:
// robots are planned one by one, each avoiding the ones already planned,
// lowest battery margin first (urgent robots before everyone), retrying with
// random orders until every robot has a path.
//
// Rolling horizon: the plan is followed for `replanEvery` steps, or until a
// goal changes, a robot is not where the plan expected, or a robot dies.
// A safety layer makes a robot wait if its planned move would collide with
// another (anything the window missed); a held-back robot triggers a replan.
//
// Dead robots (urgency kFrozen) are fixed obstacles: their path is their cell
// and they are never constrained or re-planned.

#include <chrono>
#include <memory>
#include <random>
#include <string>
#include <unordered_set>
#include <vector>

#include "grid.h"
#include "mapf_planner.h"

struct CBSParams {
    int window = 10;           // steps in which conflicts are resolved
    int replanEvery = 5;       // replan at least this often
    int maxNodes = 400;        // CBS high-level expansions per replan
    double timeLimit = 2.0;    // seconds per CBS call
    int restarts = 40;         // prioritized-planning attempts in the fallback
    double waitCost = 0.25;    // battery per waited step off a charger
    // ECBS (Barer et al. 2014): w > 1 turns CBS into bounded-suboptimal ECBS. Both levels
    // then use focal search: among the candidates whose cost is within w x the lower bound,
    // take the one with the fewest conflicts. Solutions cost at most w x optimal.
    double w = 1.0;
};

class CBS : public MAPFPlanner {
public:
    CBS(const Grid& grid, DistanceTable& dist, int numRobots, unsigned seed, CBSParams params = {});

    std::string name() const override { return ecbs() ? "ECBS" : "CBS"; }
    void setBatteries(const std::vector<double>& battery) override { battery_ = battery; }
    Config step(const Config& current, const std::vector<int>& goals,
                const std::vector<char>& urgent) override;
    std::string stats() const override;

private:
    using Path = std::vector<int>;

    // Constraints on one robot.
    struct Constraints {
        std::unordered_set<long long> vertex;  // key(cell, t): may not be at cell at step t
        std::unordered_set<long long> mid;     // key(midpoint, t): may not move through midpoint during t -> t+1
        std::vector<std::pair<int, int>> vertexList;  // (cell, t), to find the last constraint on the goal
        int maxT = -1;
    };
    struct LowResult {
        Path path;
        double cost = 0.0;
        double lb = 0.0;   // ECBS: lower bound on this robot's optimal cost (f-min of OPEN)
        bool ok = false;
    };
    // ECBS: how many times each (cell, t) and (midpoint, t) inside the window is used by
    // the other robots' current paths; the focal search counts the conflicts of a move with it.
    struct ConflictTable {
        std::unordered_map<long long, int> vertex, mid;
    };
    struct ECBSNode {
        double cost = 0.0, lb = 0.0;
        int conflicts = 0;
        long tie = 0;
        std::vector<std::shared_ptr<const Constraints>> cons;
        std::vector<std::shared_ptr<const Path>> paths;
        std::vector<double> costs, lbs;
    };
    struct Conflict {
        bool vertex = true;
        int i = -1, j = -1, where = -1, t = -1;
    };
    struct HLNode {
        double cost = 0.0;
        long tie = 0;
        std::vector<std::shared_ptr<const Constraints>> cons;
        std::vector<std::shared_ptr<const Path>> paths;
        std::vector<double> costs;
    };

    long long vkey(int cell, int t) const { return static_cast<long long>(t) * grid_.size() + cell; }
    long long mkey(int m, int t) const { return static_cast<long long>(t) * midRange_ + m; }
    int midpoint(int a, int b) const {
        return (grid_.xOf(a) + grid_.xOf(b)) * (2 * grid_.height) + (grid_.yOf(a) + grid_.yOf(b));
    }
    static int at(const Path& p, int t) { return p[std::min<size_t>(t, p.size() - 1)]; }

    void replan(const Config& cur, const std::vector<int>& goals);
    bool runCBS(const Config& starts, const std::vector<int>& goals, std::vector<Path>& out);
    bool runECBS(const Config& starts, const std::vector<int>& goals, std::vector<Path>& out);
    bool ecbs() const { return p_.w > 1.0; }
    void addToTable(ConflictTable& ct, const Path& path, int sign = 1) const;
    int pathConflicts(const ConflictTable& ct, const Path& path) const;
    int countConflicts(const std::vector<std::shared_ptr<const Path>>& paths) const;
    LowResult lowLevelFocal(int i, int start, int goal, const Constraints& cons, const ConflictTable& ct);
    LowResult lowLevelFocalBounded(int start, int goal, const Constraints& cons, double battery,
                                   const ConflictTable& ct);
    bool prioritized(const Config& starts, const std::vector<int>& goals, std::vector<Path>& out);
    bool prioritizedOnce(const Config& starts, const std::vector<int>& goals,
                         const std::vector<int>& order, std::vector<Path>& out);
    LowResult lowLevel(int i, int start, int goal, const Constraints& cons);
    LowResult lowLevelBounded(int start, int goal, const Constraints& cons, double battery);
    Path staticCompletion(int cell, int goal);
    bool findConflict(const std::vector<std::shared_ptr<const Path>>& paths, Conflict& c) const;
    Config safetyLayer(const Config& cur, Config next);
    bool timeUp() const;

    const Grid& grid_;
    DistanceTable& dist_;
    std::mt19937 rng_;
    int n_;
    CBSParams p_;
    int midRange_;

    std::vector<double> battery_;
    std::vector<char> urgent_, frozen_;

    // Plan being followed.
    std::vector<Path> paths_;
    int k_ = 0;                // steps since the last replan
    bool needReplan_ = true;
    std::vector<int> planGoals_;
    std::vector<char> planFrozen_;
    std::chrono::steady_clock::time_point t0_;

    // Statistics.
    long replans_ = 0, cbsSolved_ = 0, fallbacks_ = 0, fallbackFailed_ = 0, safetyWaits_ = 0;
    long expandedTotal_ = 0;
    double secondsTotal_ = 0.0, secondsMax_ = 0.0;
};
