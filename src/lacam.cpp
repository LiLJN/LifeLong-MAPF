#include "lacam.h"

#include "pibt_swap.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <sstream>

LaCAM::LaCAM(const Grid& grid, DistanceTable& dist, int numRobots, unsigned seed, int nodeLimit, bool swap)
    : grid_(grid),
      dist_(dist),
      rng_(seed),
      n_(numRobots),
      nodeLimit_(nodeLimit),
      swap_(swap),
      tieBreak_(numRobots),
      elapsed_(numRobots, 0.0),
      lastGoal_(numRobots, -1),
      urgent_(numRobots, 0),
      occNow_(grid.size(), -1),
      occNext_(grid.size(), -1) {
    std::uniform_real_distribution<double> u(0.0, 1.0);
    for (int i = 0; i < numRobots; ++i) tieBreak_[i] = u(rng_);
}

// ---------------------------------------------------------------- step

Config LaCAM::step(const Config& cur, const std::vector<int>& goals, const std::vector<char>& urgent) {
    urgent_ = urgent;
    std::vector<char> frozen(n_);
    for (int i = 0; i < n_; ++i) frozen[i] = urgent[i] >= kFrozen;

    // Lifelong priority: steps spent on the current goal (reset on a new goal
    // or at the goal), so robots that have waited long go first.
    for (int i = 0; i < n_; ++i) {
        if (goals[i] != lastGoal_[i]) { elapsed_[i] = 0.0; lastGoal_[i] = goals[i]; }
        if (cur[i] == goals[i]) elapsed_[i] = 0.0;
        else elapsed_[i] += 1.0;
    }

    // Keep following the last complete plan while it is still valid.
    if (planComplete_ && goals == planGoals_ && frozen == planFrozen_ &&
        planIdx_ + 1 < plan_.size() && plan_[planIdx_] == cur) {
        ++followed_;
        return plan_[++planIdx_];
    }

    planComplete_ = search(cur, goals);
    planGoals_ = goals;
    planFrozen_ = frozen;
    planIdx_ = 0;
    if (plan_.size() < 2) return cur;  // already at every goal (or nothing better found)
    return plan_[++planIdx_];
}

std::string LaCAM::stats() const {
    std::ostringstream s;
    s << "LaCAM: " << searches_ << " searches (" << solved_ << " reached every goal, " << partial_
      << " hit the node limit), " << followed_ << " steps followed a stored plan, "
      << "avg " << (searches_ ? totalNodes_ / searches_ : 0) << " / max " << maxNodes_
      << " nodes per search (limit " << nodeLimit_ << ")";
    return s.str();
}

// ---------------------------------------------------------------- high level

double LaCAM::costToGo(const Config& Q) {
    double h = 0.0;
    for (int i = 0; i < n_; ++i)
        if (mustReach_[i]) h += (*costRow_[i])[Q[i]];
    return h;
}

bool LaCAM::atGoals(const Config& Q, const std::vector<int>& goals) const {
    for (int i = 0; i < n_; ++i)
        if (mustReach_[i] && Q[i] != goals[i]) return false;
    return true;
}

LaCAM::Node* LaCAM::makeNode(Config Q, Node* parent, const std::vector<int>& goals) {
    auto node = std::make_unique<Node>();
    Node* N = node.get();
    N->Q = std::move(Q);
    N->parent = parent;
    N->h = costToGo(N->Q);
    N->priority.resize(n_);
    for (int i = 0; i < n_; ++i) {
        if (!parent) {
            N->priority[i] = elapsed_[i] + tieBreak_[i];
        } else if (N->Q[i] != goals[i]) {
            N->priority[i] = parent->priority[i] + 1.0;  // still travelling: rises
        } else {
            N->priority[i] = parent->priority[i] - std::floor(parent->priority[i]);  // at goal: drops
        }
    }
    for (int i = 0; i < n_; ++i)
        if (urgent_[i] < kFrozen) N->order.push_back(i);
    std::stable_sort(N->order.begin(), N->order.end(), [&](int a, int b) {
        return priority(a, N->priority) > priority(b, N->priority);
    });
    N->tree.push_back(Constraint{});  // start with no constraints: the plain PIBT step
    explored_.emplace(N->Q, N);
    nodes_.push_back(std::move(node));
    return N;
}

bool LaCAM::search(const Config& start, const std::vector<int>& goals) {
    ++searches_;
    nodes_.clear();
    explored_.clear();

    costRow_.resize(n_);
    for (int i = 0; i < n_; ++i) costRow_[i] = &dist_.costTable(goals[i]);
    // Of the robots sharing a goal cell, only the closest must reach it.
    mustReach_.assign(n_, 1);
    for (int i = 0; i < n_; ++i)
        for (int j = 0; j < n_; ++j)
            if (j != i && goals[j] == goals[i] &&
                ((*costRow_[j])[start[j]] < (*costRow_[i])[start[i]] ||
                 ((*costRow_[j])[start[j]] == (*costRow_[i])[start[i]] && j < i)))
                mustReach_[i] = 0;

    Node* root = makeNode(start, nullptr, goals);
    Node* best = root;
    Node* goal = nullptr;
    std::vector<Node*> open{root};  // depth-first: the newest configuration first
    // Each iteration tries one constraint set; cap those too, since a hopeless
    // search can try many sets that produce no new configuration.
    const long iterLimit = 20L * nodeLimit_;
    long iters = 0;

    while (!open.empty() && static_cast<int>(nodes_.size()) < nodeLimit_ && iters++ < iterLimit) {
        Node* N = open.back();
        if (atGoals(N->Q, goals)) { goal = N; break; }
        if (N->tree.empty()) { open.pop_back(); continue; }

        Constraint C = std::move(N->tree.front());
        N->tree.pop_front();

        // Lazily add the next level of the constraint tree: every move (and
        // the wait) of the next robot in N's order.
        if (C.who.size() < N->order.size()) {
            const int i = N->order[C.who.size()];
            std::vector<int> moves = grid_.neighbors(N->Q[i]);
            moves.push_back(N->Q[i]);
            std::shuffle(moves.begin(), moves.end(), rng_);
            for (int u : moves) {
                Constraint child = C;
                child.who.push_back(i);
                child.where.push_back(u);
                N->tree.push_back(std::move(child));
            }
        }

        Config Q;
        if (!generate(*N, C, goals, Q)) continue;
        auto it = explored_.find(Q);
        if (it != explored_.end()) {
            open.push_back(it->second);  // known configuration: revisit it (try its next constraints)
            continue;
        }
        Node* M = makeNode(std::move(Q), N, goals);
        open.push_back(M);
        if (M->h < best->h) best = M;
    }

    const int used = static_cast<int>(nodes_.size());
    totalNodes_ += used;
    maxNodes_ = std::max(maxNodes_, used);
    if (goal) ++solved_;
    else ++partial_;

    // Follow the parent links back to the start.
    Node* target = goal ? goal : best;
    plan_.clear();
    for (Node* p = target; p; p = p->parent) plan_.push_back(p->Q);
    std::reverse(plan_.begin(), plan_.end());

    // Nothing better than where we are: take the plain PIBT step instead of waiting.
    if (!goal && plan_.size() < 2) {
        Config Q;
        if (generate(*root, Constraint{}, goals, Q)) plan_.push_back(Q);
    }
    return goal != nullptr;
}

// ---------------------------------------------------------------- low level: PIBT

void LaCAM::reserve(int i, int v) {
    next_[i] = v;
    occNext_[v] = i;
    touched_.push_back(v);
}

bool LaCAM::generate(const Node& N, const Constraint& C, const std::vector<int>& goals, Config& out) {
    const Config& Q = N.Q;
    next_.assign(n_, -1);
    touched_.clear();
    failed_ = false;
    for (int i = 0; i < n_; ++i) occNow_[Q[i]] = i;

    bool ok = true;
    // Dead robots stay where they are.
    for (int i = 0; i < n_; ++i)
        if (urgent_[i] >= kFrozen) reserve(i, Q[i]);
    // Constrained moves first; reject the set if two of them collide.
    for (size_t k = 0; ok && k < C.who.size(); ++k) {
        const int i = C.who[k], u = C.where[k];
        const int j = occNow_[u];
        if (occNext_[u] != -1 ||                                     // vertex conflict
            (j != -1 && j != i && next_[j] == Q[i]) ||               // swap
            crossesDecided(i, Q[i], u, Q)) {                         // diagonal crossing
            ok = false;
            break;
        }
        reserve(i, u);
    }
    // Everyone else by PIBT, in N's priority order.
    if (ok) {
        for (int i : N.order) {
            if (next_[i] == -1) plan(i, -1, Q, goals);
            if (failed_) { ok = false; break; }
        }
    }

    if (ok) out = next_;
    for (int i = 0; i < n_; ++i) occNow_[Q[i]] = -1;
    for (int v : touched_) occNext_[v] = -1;
    return ok;
}

// Same as PIBT::plan, plus: when robot i cannot move and its own cell is already
// reserved by a robot other than the one pushing it (a constrained robot), the
// constraint set is impossible.
bool LaCAM::plan(int i, int pusher, const Config& Q, const std::vector<int>& goals) {
    const int here = Q[i];
    const std::vector<double>& cost = *costRow_[i];

    std::vector<int> cands = grid_.neighbors(here);
    cands.push_back(here);
    std::shuffle(cands.begin(), cands.end(), rng_);
    std::stable_sort(cands.begin(), cands.end(), [&](int a, int b) {
        const double da = cost[a], db = cost[b];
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
        auto costOf = [&](int a, int v) { return (*costRow_[a])[v]; };
        swapAgent = pibt_swap::findSwapAgent(grid_, occNow_, goals, costOf, Q, next_, i, here, cands[0]);
        if (swapAgent != -1) std::reverse(cands.begin(), cands.end());
    }
    auto pull = [&]() {
        if (swapAgent != -1 && next_[swapAgent] == -1 && occNext_[here] == -1 &&
            !crossesDecided(swapAgent, Q[swapAgent], here, Q))
            reserve(swapAgent, here);
    };

    for (int v : cands) {
        if (occNext_[v] != -1) continue;
        const int j = occNow_[v];
        if (j != -1 && j != i && next_[j] == here) continue;
        if (crossesDecided(i, here, v, Q)) continue;

        reserve(i, v);
        if (j != -1 && j != i && next_[j] == -1 && !plan(j, i, Q, goals)) {
            if (failed_) return false;
            continue;
        }
        pull();
        return true;
    }

    if (occNext_[here] != -1 && occNext_[here] != pusher && occNext_[here] != i) failed_ = true;
    reserve(i, here);
    return false;
}

bool LaCAM::crossesDecided(int i, int here, int v, const Config& Q) const {
    if (!grid_.isDiagonal(here, v)) return false;
    const int corners[2] = {grid_.index(grid_.xOf(v), grid_.yOf(here)),
                            grid_.index(grid_.xOf(here), grid_.yOf(v))};
    for (int c : corners) {
        const int k = occNow_[c];
        if (k != -1 && k != i && next_[k] != -1 && grid_.crosses(here, v, Q[k], next_[k])) return true;
    }
    return false;
}
