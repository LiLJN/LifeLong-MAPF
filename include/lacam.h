#pragma once
// LaCAM: Lazy Constraints Addition search for MAPF (Okumura, AAAI 2023),
// with PIBT as the successor generator, used here in a lifelong setting.
//
// The successor generator is PIBT with the swap rule (pibt_swap.h): two robots
// meeting head-on in a corridor or dead end back out and trade places right
// away, instead of LaCAM only finding that at the end of a long plan (which, in
// lifelong use, is replanned before it is reached).
//
// PIBT alone is greedy: each step every robot takes its best free move, so it
// can loop forever in a dead end (a robot that must back out of a corridor never
// will, because backing out looks worse). LaCAM searches over whole
// configurations (one cell per robot) instead:
//
//   high level  depth-first search over configurations, from the current one
//               until every robot is on its goal. Configurations already seen
//               are not expanded again.
//   low level   each configuration keeps a breadth-first tree of constraints
//               "robot i moves to cell u", added one robot at a time in
//               priority order. Each time the configuration is revisited, the
//               next constraint set is tried: PIBT fills in the moves of the
//               unconstrained robots, giving a new successor configuration.
//               With no constraints the successor is the plain PIBT step, so
//               LaCAM behaves like PIBT until PIBT gets stuck, and then tries
//               the alternatives PIBT would never pick.
//
// Shared goals: if several robots have the same goal cell (their goal lists
// overlap), only the one closest to it must be there for the search to finish;
// the others are still steered toward it and get it once the first moves on.
//
// Lifelong use: each step, if the goals are unchanged and the robots are where
// the last plan said they would be, the next configuration of that plan is
// returned. Otherwise it searches again. If the search reaches its node limit
// without reaching every goal (or the goals are impossible, e.g. two robots with
// the same goal cell), it moves one step toward the best configuration found
// (smallest total cost-to-go).

#include <deque>
#include <memory>
#include <random>
#include <string>
#include <unordered_map>
#include <vector>

#include "grid.h"
#include "mapf_planner.h"

class LaCAM : public MAPFPlanner {
public:
    LaCAM(const Grid& grid, DistanceTable& dist, int numRobots, unsigned seed, int nodeLimit = 1000,
          bool swap = true);

    std::string name() const override { return "LaCAM"; }
    Config step(const Config& current, const std::vector<int>& goals,
                const std::vector<char>& urgent) override;
    std::string stats() const override;

private:
    static constexpr double kUrgentBoost = 1e9;

    // Low-level node: constraints "robot who[k] moves to where[k]".
    struct Constraint {
        std::vector<int> who;
        std::vector<int> where;
    };
    // High-level node: one configuration of all robots.
    struct Node {
        Config Q;
        Node* parent = nullptr;
        std::vector<double> priority;     // PIBT priorities at this configuration
        std::vector<int> order;           // robots that can move, highest priority first
        std::deque<Constraint> tree;      // constraint sets still to try
        double h = 0.0;                   // total cost-to-go
    };
    struct ConfigHash {
        size_t operator()(const Config& q) const {
            size_t h = q.size();
            for (int v : q) h ^= static_cast<size_t>(v) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
            return h;
        }
    };

    // Search from `start` to `goals`. Fills plan_ with the configurations
    // to follow. Returns true if every goal is reached.
    bool search(const Config& start, const std::vector<int>& goals);
    Node* makeNode(Config Q, Node* parent, const std::vector<int>& goals);
    double costToGo(const Config& Q);
    bool atGoals(const Config& Q, const std::vector<int>& goals) const;

    // PIBT with constraints: the successor of N.Q under C. False if C cannot be
    // satisfied (two constrained robots collide, or a robot can't get out of
    // the way of a constrained one).
    bool generate(const Node& N, const Constraint& C, const std::vector<int>& goals, Config& out);
    bool plan(int i, int pusher, const Config& Q, const std::vector<int>& goals);
    bool crossesDecided(int i, int here, int v, const Config& Q) const;
    void reserve(int i, int v);

    double priority(int i, const std::vector<double>& base) const {
        return base[i] + urgent_[i] * kUrgentBoost;
    }

    const Grid& grid_;
    DistanceTable& dist_;
    std::mt19937 rng_;
    int n_;
    int nodeLimit_;
    bool swap_;  // PIBT swap rule in the successor generator (pibt_swap.h)

    // Lifelong priorities carried across steps (as in PIBT): time spent on the
    // current goal, plus a random tie-break.
    std::vector<double> tieBreak_;
    std::vector<double> elapsed_;
    std::vector<int> lastGoal_;
    std::vector<char> urgent_;

    // The plan being followed.
    std::vector<Config> plan_;
    size_t planIdx_ = 0;
    std::vector<int> planGoals_;
    std::vector<char> planFrozen_;
    bool planComplete_ = false;

    // Search storage, cleared each search.
    std::vector<std::unique_ptr<Node>> nodes_;
    std::unordered_map<Config, Node*, ConfigHash> explored_;

    // Per search: each robot's cost-to-go table, and whether the search must
    // put it on its goal (false for all but one robot sharing a goal cell).
    std::vector<const std::vector<double>*> costRow_;
    std::vector<char> mustReach_;

    // Successor-generator scratch.
    Config next_;
    std::vector<int> occNow_, occNext_, touched_;
    bool failed_ = false;

    // Statistics.
    long searches_ = 0, solved_ = 0, partial_ = 0, followed_ = 0, totalNodes_ = 0;
    int maxNodes_ = 0;
};
