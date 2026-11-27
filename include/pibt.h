#pragma once
// PIBT: Priority Inheritance with Backtracking (Okumura et al., 2019/2022),
// lifelong version: a robot's priority resets whenever it gets a new goal.
// Robots with a higher urgency level (they need to charge) are always planned first.
// With the swap rule (pibt_swap.h, on by default), two robots meeting head-on
// in a corridor or dead end back out and trade places instead of waiting forever.

#include <random>
#include <string>
#include <vector>

#include "grid.h"
#include "mapf_planner.h"

class PIBT : public MAPFPlanner {
public:
    PIBT(const Grid& grid, DistanceTable& dist, int numRobots, unsigned seed, bool swap = true);

    std::string name() const override { return "PIBT"; }
    Config step(const Config& current, const std::vector<int>& goals,
                const std::vector<char>& urgent) override;

    // Priority used for ordering in the last step (includes the urgency boost).
    double priority(int i) const { return priority_[i] + urgent_[i] * kUrgentBoost; }

private:
    // Added per urgency level. Larger than any step count, so every robot
    // outranks every robot at a lower level; within a level the usual
    // "waited longest goes first" order still applies.
    static constexpr double kUrgentBoost = 1e9;

    // Try to reserve a next cell for robot i; may push (recursively plan) the
    // robot standing there. Returns false if i had to stay put.
    bool plan(int i, const Config& cur, const std::vector<int>& goals);
    bool crossesDecided(int i, int here, int v, const Config& cur) const;

    const Grid& grid_;
    DistanceTable& dist_;
    std::mt19937 rng_;
    bool swap_;  // swap rule (pibt_swap.h): robots meeting head-on in a corridor trade places

    std::vector<double> tieBreak_;  // in [0,1): breaks ties between equal priorities
    std::vector<double> priority_;
    std::vector<int> lastGoal_;
    std::vector<char> urgent_;      // urgency levels from the last step()

    Config next_;                   // next_[i] = reserved cell, -1 = undecided
    std::vector<int> occNow_;       // cell -> robot currently there, -1 = empty
    std::vector<int> occNext_;      // cell -> robot that reserved it, -1 = free
};
