#include "pibt.h"

#include "pibt_swap.h"

#include <algorithm>
#include <numeric>

PIBT::PIBT(const Grid& grid, DistanceTable& dist, int numRobots, unsigned seed, bool swap)
    : grid_(grid),
      dist_(dist),
      rng_(seed),
      swap_(swap),
      tieBreak_(numRobots),
      priority_(numRobots),
      lastGoal_(numRobots, -1),
      urgent_(numRobots, 0),
      occNow_(grid.size(), -1),
      occNext_(grid.size(), -1) {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    for (int i = 0; i < numRobots; ++i) priority_[i] = tieBreak_[i] = u(rng_);
}

Config PIBT::step(const Config& cur, const std::vector<int>& goals,
                  const std::vector<char>& urgent) {
    const int n = static_cast<int>(cur.size());
    urgent_ = urgent;

    // 1. Update priorities. Robots that have been travelling toward their
    //    current goal the longest get the highest priority, so nobody starves.
    for (int i = 0; i < n; ++i) {
        if (goals[i] != lastGoal_[i]) { priority_[i] = tieBreak_[i]; lastGoal_[i] = goals[i]; }
        if (cur[i] == goals[i]) priority_[i] = tieBreak_[i];  // parked: lowest priority
        else priority_[i] += 1.0;
    }

    // 2. Decide robots in descending priority, higher urgency levels (robots
    //    that need to charge) first. A robot already decided because someone
    //    pushed it is skipped.
    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(),
                     [&](int a, int b) { return priority(a) > priority(b); });

    next_.assign(n, -1);
    for (int i = 0; i < n; ++i) occNow_[cur[i]] = i;
    // Dead robots stay put: reserve their cells before anyone is planned, so
    // nobody can push them or move onto them.
    for (int i = 0; i < n; ++i)
        if (urgent_[i] >= kFrozen) { next_[i] = cur[i]; occNext_[cur[i]] = i; }
    for (int i : order)
        if (next_[i] == -1) plan(i, cur, goals);

    // 3. Clear the scratch tables (only the cells we touched).
    for (int i = 0; i < n; ++i) {
        occNow_[cur[i]] = -1;
        occNext_[next_[i]] = -1;
    }
    return next_;
}

bool PIBT::plan(int i, const Config& cur, const std::vector<int>& goals) {
    const int here = cur[i];
    const int goal = goals[i];

    // Candidates: neighbors + wait, best first. Shuffle first so ties break randomly,
    // then prefer cells with a cheaper path to the goal, then a straight move over
    // a diagonal one (a diagonal move costs more), then cells nobody is standing on.
    std::vector<int> cands = grid_.neighbors(here);
    cands.push_back(here);
    std::shuffle(cands.begin(), cands.end(), rng_);
    std::stable_sort(cands.begin(), cands.end(), [&](int a, int b) {
        const double da = dist_.cost(goal, a), db = dist_.cost(goal, b);
        if (da != db) return da < db;
        const bool diagA = grid_.isDiagonal(here, a), diagB = grid_.isDiagonal(here, b);
        if (diagA != diagB) return diagB;
        const bool oa = occNow_[a] != -1 && occNow_[a] != i;
        const bool ob = occNow_[b] != -1 && occNow_[b] != i;
        return oa < ob;
    });

    // Swap rule: if i and another robot must trade places in a corridor, i
    // backs off (tries its moves worst first) and pulls that robot after it.
    int swapAgent = -1;
    if (swap_) {
        auto costOf = [&](int a, int v) { return dist_.cost(goals[a], v); };
        swapAgent = pibt_swap::findSwapAgent(grid_, occNow_, goals, costOf, cur, next_, i, here, cands[0]);
        if (swapAgent != -1) std::reverse(cands.begin(), cands.end());
    }

    for (int v : cands) {
        if (occNext_[v] != -1) continue;           // already reserved for next step
        const int j = occNow_[v];                  // robot currently on v, if any
        if (j != -1 && j != i && next_[j] == here) continue;  // would swap head-on with j
        if (crossesDecided(i, here, v, cur)) continue;          // would cross a diagonal move

        next_[i] = v;
        occNext_[v] = i;

        // Priority inheritance: j is in the way and hasn't decided yet, so j must
        // move now, using i's priority. If j can't, j keeps v and i backtracks.
        if (j != -1 && j != i && next_[j] == -1 && !plan(j, cur, goals)) continue;
        // Pull the swap partner into the cell i just left.
        if (swapAgent != -1 && next_[swapAgent] == -1 && occNext_[here] == -1 &&
            !crossesDecided(swapAgent, cur[swapAgent], here, cur)) {
            next_[swapAgent] = here;
            occNext_[here] = swapAgent;
        }
        return true;
    }

    // No valid cell: stay put and tell whoever pushed us that the push failed.
    next_[i] = here;
    occNext_[here] = i;
    return false;
}

// True if moving here->v diagonally would cut across a robot that has already
// decided the opposite diagonal of the same 2x2 square. Robots that have not
// decided yet check against this move when they decide.
bool PIBT::crossesDecided(int i, int here, int v, const Config& cur) const {
    if (!grid_.isDiagonal(here, v)) return false;
    const int corners[2] = {grid_.index(grid_.xOf(v), grid_.yOf(here)),
                            grid_.index(grid_.xOf(here), grid_.yOf(v))};
    for (int c : corners) {
        const int k = occNow_[c];
        if (k != -1 && k != i && next_[k] != -1 && grid_.crosses(here, v, cur[k], next_[k]))
            return true;
    }
    return false;
}
