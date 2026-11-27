#pragma once
// The "swap" rule for PIBT, from Okumura, "Engineering LaCAM*: Towards
// Real-Time, Large-Scale, and Near-Optimal Multi-Agent Pathfinding" (AAMAS 2024).
//
// Plain PIBT cannot get two robots past each other in a corridor or dead end:
// if robot i wants robot j's cell and j's only way out is i's cell, pushing
// fails and i waits, forever. With the swap rule, i detects this and does the
// opposite of what it wants: it backs away (its candidate moves are tried worst
// first), and pulls j along into the cell it just left. After a few steps they
// reach a cell with room to step aside, and the normal rules take over.
//
//   swapRequired  walk from j away from i along the corridor (while that is the
//                 way i wants to go). If a cell with a side exit is found, j can
//                 step aside: no swap needed. Otherwise it is needed, if the
//                 swap actually helps both (j gets closer to its goal by moving
//                 to i's side, and i by moving to j's side).
//   swapPossible  walk from i away from j (the way i would back off) looking for
//                 a cell with a side exit, where the two can trade places.
//
// The paper's rule is adapted here; see findSwapAgent.
//
// A cell does not count as an exit if it is a dead-end cell (one neighbor)
// occupied by a robot sitting on its goal there.
//
// cost(agent, cell) is the agent's cost-to-go; occNow[cell] the robot on it now.

#include <vector>

#include "grid.h"

namespace pibt_swap {

inline int freeNeighborsExcept(const Grid& g, const std::vector<int>& occNow, const std::vector<int>& goals,
                        int v, int except, int& other) {
    int n = 0;
    for (int u : g.neighbors(v)) {
        const int a = occNow[u];
        const bool parked = g.neighbors(u).size() == 1 && a != -1 && goals[a] == u;
        if (u == except || parked) continue;
        ++n;
        other = u;
    }
    return n;
}

template <class Cost>
bool swapRequired(const Grid& g, const std::vector<int>& occNow, const std::vector<int>& goals,
                  const Cost& cost, int pusher, int puller, int vPusherOrigin, int vPullerOrigin) {
    // Only if the pusher actually wants the puller's cell. (Without this, a
    // robot parked on its goal next to another counts as "needing" a swap, and
    // the two shuffle back and forth forever, e.g. in a charging bay.)
    if (!(cost(pusher, vPullerOrigin) < cost(pusher, vPusherOrigin))) return false;
    int vPusher = vPusherOrigin, vPuller = vPullerOrigin;
    for (int guard = 0; cost(pusher, vPuller) < cost(pusher, vPusher) && guard < g.size(); ++guard) {
        int next = -1;
        const int n = freeNeighborsExcept(g, occNow, goals, vPuller, vPusher, next);
        if (n >= 2) return false;  // the puller can step aside: no swap needed
        if (n <= 0) break;         // end of the dead end
        vPusher = vPuller;
        vPuller = next;
    }
    return cost(puller, vPusher) < cost(puller, vPuller) &&
           (cost(pusher, vPusher) == 0 || cost(pusher, vPuller) < cost(pusher, vPusher));
}

inline bool swapPossible(const Grid& g, const std::vector<int>& occNow, const std::vector<int>& goals,
                  int vPusherOrigin, int vPullerOrigin) {
    int vPusher = vPusherOrigin, vPuller = vPullerOrigin;
    for (int guard = 0; vPuller != vPusherOrigin && guard < g.size(); ++guard) {
        int next = -1;
        const int n = freeNeighborsExcept(g, occNow, goals, vPuller, vPusher, next);
        if (n >= 2) return true;   // room to trade places here
        if (n <= 0) return false;  // dead end behind as well
        vPusher = vPuller;
        vPuller = next;
    }
    return false;
}

// The robot that robot i should swap with, or -1. `best` is i's most wanted
// cell, `here` its current cell, Q the current configuration, next[k] == -1 for
// robots not yet decided.
//
// Two changes from the paper's rule, both from oscillations seen in testing:
//  - The robot j in the way must be coming head-on (it wants i's cell) or be
//    parked on its goal. If j is heading the same way as i, a normal push moves
//    it along; swapping would pull it backwards against its goal, and the two
//    bob back and forth in the corridor.
//  - The paper's second ("clear") case, where a neighbor stuck behind i makes i
//    back off, is left out: it fired between robots that were not stuck (e.g. a
//    robot parked on its charger), making them shuffle in place forever.
template <class Cost>
int findSwapAgent(const Grid& g, const std::vector<int>& occNow, const std::vector<int>& goals,
                  const Cost& cost, const std::vector<int>& Q, const std::vector<int>& next,
                  int i, int here, int best) {
    const int j = occNow[best];
    if (j == -1 || j == i || next[j] != -1) return -1;
    const bool headOn = cost(j, here) < cost(j, Q[j]);
    const bool parked = Q[j] == goals[j];
    if (!headOn && !parked) return -1;
    if (swapRequired(g, occNow, goals, cost, i, j, here, Q[j]) &&
        swapPossible(g, occNow, goals, Q[j], here)) {
        return j;
    }
    return -1;
}

}  // namespace pibt_swap
