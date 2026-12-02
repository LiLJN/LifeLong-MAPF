#include "cbs.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <queue>
#include <set>
#include <tuple>
#include <sstream>
#include <unordered_map>

namespace {
constexpr double kNoBattery = std::numeric_limits<double>::infinity();
}

CBS::CBS(const Grid& grid, DistanceTable& dist, int numRobots, unsigned seed, CBSParams params)
    : grid_(grid),
      dist_(dist),
      rng_(seed),
      n_(numRobots),
      p_(params),
      midRange_(4 * grid.width * grid.height),
      battery_(numRobots, kNoBattery),
      urgent_(numRobots, 0),
      frozen_(numRobots, 0) {}

bool CBS::timeUp() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0_).count() > p_.timeLimit;
}

// ---------------------------------------------------------------- step

Config CBS::step(const Config& cur, const std::vector<int>& goals, const std::vector<char>& urgent) {
    urgent_ = urgent;
    for (int i = 0; i < n_; ++i) frozen_[i] = urgent[i] >= kFrozen;

    // Replan when the plan is stale: time is up, a goal changed, a robot died,
    // or a robot is not where the plan expected (held back last step).
    bool stale = needReplan_ || k_ >= p_.replanEvery || goals != planGoals_ || frozen_ != planFrozen_;
    for (int i = 0; !stale && i < n_; ++i)
        if (at(paths_[i], k_) != cur[i]) stale = true;
    if (stale) replan(cur, goals);

    Config planned(n_);
    for (int i = 0; i < n_; ++i) planned[i] = at(paths_[i], k_ + 1);
    Config next = safetyLayer(cur, planned);
    if (next != planned) needReplan_ = true;
    ++k_;
    return next;
}

void CBS::replan(const Config& cur, const std::vector<int>& goals) {
    t0_ = std::chrono::steady_clock::now();
    ++replans_;
    std::vector<Path> paths;
    if (ecbs() ? runECBS(cur, goals, paths) : runCBS(cur, goals, paths)) {
        ++cbsSolved_;
    } else {
        ++fallbacks_;
        if (!prioritized(cur, goals, paths)) ++fallbackFailed_;
    }
    paths_ = std::move(paths);
    planGoals_ = goals;
    planFrozen_ = frozen_;
    k_ = 0;
    needReplan_ = false;
    const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0_).count();
    secondsTotal_ += secs;
    secondsMax_ = std::max(secondsMax_, secs);
}

// Take each robot's next planned cell, then make robots wait until no two
// collide: a robot moving into a cell someone else will occupy waits, and of
// two moves with the same midpoint (swap or crossing) the later one waits.
Config CBS::safetyLayer(const Config& cur, Config next) {
    for (int i = 0; i < n_; ++i)
        if (frozen_[i]) next[i] = cur[i];
    bool changed = true;
    std::unordered_map<int, int> occ, mids;
    while (changed) {
        changed = false;
        occ.clear();
        mids.clear();
        for (int i = 0; i < n_ && !changed; ++i) {
            auto o = occ.find(next[i]);
            if (o != occ.end()) {
                const int j = o->second;
                const int k = next[i] != cur[i] ? i : j;  // the mover waits
                if (next[k] != cur[k]) {
                    next[k] = cur[k];
                    changed = true;
                    ++safetyWaits_;
                    break;
                }
            }
            occ[next[i]] = i;
            if (next[i] != cur[i]) {
                const int m = midpoint(cur[i], next[i]);
                if (mids.count(m)) {
                    next[i] = cur[i];
                    changed = true;
                    ++safetyWaits_;
                    break;
                }
                mids[m] = i;
            }
        }
    }
    return next;
}

std::string CBS::stats() const {
    std::ostringstream s;
    s << name() << ": " << replans_ << " replans (" << cbsSolved_ << " solved by " << name() << ", " << fallbacks_
      << " fell back to prioritized planning, " << fallbackFailed_ << " of those left a robot without a path), "
      << safetyWaits_ << " safety waits, avg " << (replans_ ? expandedTotal_ / replans_ : 0)
      << " high-level nodes, " << std::fixed;
    s.precision(1);
    s << (replans_ ? 1000.0 * secondsTotal_ / replans_ : 0.0) << " ms avg / " << 1000.0 * secondsMax_
      << " ms max per replan (window " << p_.window << ", replan every " << p_.replanEvery;
    if (ecbs()) s << ", w " << p_.w;
    s << ")";
    return s.str();
}

// ---------------------------------------------------------------- low level

CBS::Path CBS::staticCompletion(int cell, int goal) {
    const std::vector<double>& h = dist_.costTable(goal);
    Path path{cell};
    while (cell != goal) {
        int best = -1;
        double bestF = kNoBattery;
        for (int v : grid_.neighbors(cell)) {
            const double f = dist_.moveCost(cell, v) + h[v];
            if (f < bestF) { bestF = f; best = v; }
        }
        if (best == -1) break;  // unreachable (should not happen: checked before)
        cell = best;
        path.push_back(cell);
    }
    return path;
}

// Battery bound first; if no path fits in the battery, the cheapest path anyway.
CBS::LowResult CBS::lowLevel(int i, int start, int goal, const Constraints& cons) {
    if (frozen_[i]) return LowResult{Path{start}, 0.0, 0.0, true};
    LowResult r = lowLevelBounded(start, goal, cons, battery_[i]);
    if (!r.ok && battery_[i] < kNoBattery) r = lowLevelBounded(start, goal, cons, kNoBattery);
    return r;
}

CBS::LowResult CBS::lowLevelBounded(int start, int goal, const Constraints& cons, double battery) {
    LowResult res;
    const std::vector<double>& h = dist_.costTable(goal);
    if (h[start] >= DistanceTable::kInf || h[start] > battery + 1e-9) return res;

    int goalLast = -1;
    for (const auto& [c, t] : cons.vertexList)
        if (c == goal) goalLast = std::max(goalLast, t);

    struct Item {
        double f, g;
        long tie;
        int cell, t;
        bool operator>(const Item& o) const {
            if (f != o.f) return f > o.f;
            if (g != o.g) return g < o.g;  // deeper first on ties
            return tie > o.tie;
        }
    };
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
    std::unordered_map<long long, double> best;
    std::unordered_map<long long, long long> parent;  // state -> previous state (-1 = none)
    long tie = 0;
    open.push({h[start], 0.0, tie++, start, 0});
    best[vkey(start, 0)] = 0.0;
    parent[vkey(start, 0)] = -1;

    while (!open.empty()) {
        const Item it = open.top();
        open.pop();
        const long long key = vkey(it.cell, it.t);
        if (it.g > best[key]) continue;

        if (it.t > cons.maxT || (it.cell == goal && goalLast < it.t)) {
            Path rev;
            for (long long s = key; s != -1; s = parent[s]) rev.push_back(static_cast<int>(s % grid_.size()));
            std::reverse(rev.begin(), rev.end());
            const Path tail = staticCompletion(it.cell, goal);
            rev.insert(rev.end(), tail.begin() + 1, tail.end());
            res.path = std::move(rev);
            res.cost = it.g + h[it.cell];
            res.ok = true;
            return res;
        }

        auto expand = [&](int nxt, double cost) {
            if (h[nxt] >= DistanceTable::kInf) return;  // blocked (dead robot) or cut off
            if (cons.vertex.count(vkey(nxt, it.t + 1))) return;
            if (nxt != it.cell && cons.mid.count(mkey(midpoint(it.cell, nxt), it.t))) return;
            const double ng = it.g + cost;
            if (ng + h[nxt] > battery + 1e-9) return;  // battery would run out before the goal
            const long long nk = vkey(nxt, it.t + 1);
            auto b = best.find(nk);
            if (b == best.end() || ng < b->second) {
                best[nk] = ng;
                parent[nk] = key;
                open.push({ng + h[nxt], ng, tie++, nxt, it.t + 1});
            }
        };
        expand(it.cell, p_.waitCost);
        for (int v : grid_.neighbors(it.cell)) expand(v, dist_.moveCost(it.cell, v));
    }
    return res;
}

// ---------------------------------------------------------------- high level

bool CBS::findConflict(const std::vector<std::shared_ptr<const Path>>& paths, Conflict& c) const {
    std::unordered_map<int, int> occ, mids;
    for (int t = 0; t <= p_.window; ++t) {
        occ.clear();
        for (int i = 0; i < n_; ++i) {
            const int cell = at(*paths[i], t);
            auto o = occ.find(cell);
            if (o != occ.end()) { c = Conflict{true, o->second, i, cell, t}; return true; }
            occ[cell] = i;
        }
        if (t == p_.window) break;
        mids.clear();
        for (int i = 0; i < n_; ++i) {
            const int a = at(*paths[i], t), b = at(*paths[i], t + 1);
            if (a == b) continue;
            const int m = midpoint(a, b);
            auto o = mids.find(m);
            if (o != mids.end()) { c = Conflict{false, o->second, i, m, t}; return true; }
            mids[m] = i;
        }
    }
    return false;
}

bool CBS::runCBS(const Config& starts, const std::vector<int>& goals, std::vector<Path>& out) {
    auto empty = std::make_shared<const Constraints>();
    HLNode root;
    root.cons.assign(n_, empty);
    for (int i = 0; i < n_; ++i) {
        LowResult r = lowLevel(i, starts[i], goals[i], *empty);
        if (!r.ok) return false;
        root.paths.push_back(std::make_shared<const Path>(std::move(r.path)));
        root.costs.push_back(r.cost);
    }
    root.cost = std::accumulate(root.costs.begin(), root.costs.end(), 0.0);

    auto cmp = [](const std::shared_ptr<HLNode>& a, const std::shared_ptr<HLNode>& b) {
        if (a->cost != b->cost) return a->cost > b->cost;
        return a->tie > b->tie;
    };
    std::priority_queue<std::shared_ptr<HLNode>, std::vector<std::shared_ptr<HLNode>>, decltype(cmp)> open(cmp);
    long tie = 0;
    root.tie = tie++;
    open.push(std::make_shared<HLNode>(std::move(root)));

    int expanded = 0;
    bool solved = false;
    while (!open.empty()) {
        if (expanded >= p_.maxNodes || timeUp()) break;
        std::shared_ptr<HLNode> N = open.top();
        open.pop();
        Conflict c;
        if (!findConflict(N->paths, c)) {
            out.clear();
            for (const auto& p : N->paths) out.push_back(*p);
            solved = true;
            break;
        }
        ++expanded;
        for (int agent : {c.i, c.j}) {
            if (frozen_[agent]) continue;  // a dead robot can't be asked to move
            auto cons = std::make_shared<Constraints>(*N->cons[agent]);
            if (c.vertex) {
                cons->vertex.insert(vkey(c.where, c.t));
                cons->vertexList.push_back({c.where, c.t});
            } else {
                cons->mid.insert(mkey(c.where, c.t));
            }
            cons->maxT = std::max(cons->maxT, c.t);
            LowResult r = lowLevel(agent, starts[agent], goals[agent], *cons);
            if (!r.ok) continue;
            auto child = std::make_shared<HLNode>(*N);
            child->cons[agent] = cons;
            child->paths[agent] = std::make_shared<const Path>(std::move(r.path));
            child->cost += r.cost - child->costs[agent];
            child->costs[agent] = r.cost;
            child->tie = tie++;
            open.push(child);
        }
    }
    expandedTotal_ += expanded;
    return solved;
}

// Fallback: plan robots one by one, each avoiding the ones already planned
// (inside the window). Dead robots first (they can't move), then urgent robots,
// then lowest battery margin first; then random orders until all have a path.
bool CBS::prioritized(const Config& starts, const std::vector<int>& goals, std::vector<Path>& out) {
    std::vector<int> fixedPart, order;
    for (int i = 0; i < n_; ++i) (frozen_[i] ? fixedPart : order).push_back(i);
    std::vector<double> margin(n_);
    for (int i = 0; i < n_; ++i) {
        const double d = dist_.cost(goals[i], starts[i]);
        margin[i] = (battery_[i] < kNoBattery ? battery_[i] : 1e9) - (d < DistanceTable::kInf ? d : 0.0);
    }
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        if (urgent_[a] != urgent_[b]) return urgent_[a] > urgent_[b];
        return margin[a] < margin[b];
    });

    std::vector<Path> best;
    int bestFailed = n_ + 1;
    for (int k = 0; k < p_.restarts; ++k) {
        if (k) std::shuffle(order.begin(), order.end(), rng_);
        std::vector<int> full = fixedPart;
        full.insert(full.end(), order.begin(), order.end());
        std::vector<Path> paths;
        if (prioritizedOnce(starts, goals, full, paths)) { out = std::move(paths); return true; }
        int failed = 0;
        for (int i = 0; i < n_; ++i)
            if (!frozen_[i] && paths[i].size() == 1 && starts[i] != goals[i]) ++failed;
        if (failed < bestFailed) { bestFailed = failed; best = std::move(paths); }
    }
    out = std::move(best);
    return false;
}

bool CBS::prioritizedOnce(const Config& starts, const std::vector<int>& goals,
                          const std::vector<int>& order, std::vector<Path>& out) {
    out.assign(n_, Path{});
    Constraints reserved;
    reserved.maxT = p_.window;
    bool allOk = true;
    for (int i : order) {
        LowResult r = lowLevel(i, starts[i], goals[i], reserved);
        Path path = r.ok ? std::move(r.path) : Path{starts[i]};
        if (!r.ok) allOk = false;
        for (int t = 0; t <= p_.window; ++t) {
            const int c = at(path, t);
            if (reserved.vertex.insert(vkey(c, t)).second) reserved.vertexList.push_back({c, t});
            if (t < p_.window) {
                const int a = at(path, t), b = at(path, t + 1);
                if (a != b) reserved.mid.insert(mkey(midpoint(a, b), t));
            }
        }
        out[i] = std::move(path);
    }
    return allOk;
}

// ---------------------------------------------------------------- ECBS
//
// Same constraints, conflicts, window, node/time limits and prioritized fallback as
// CBS above; only the choice of what to expand changes (focal search, Barer et al. 2014):
//   low level   OPEN holds states by f = g + h. FOCAL = states with f <= w * f_min.
//               Expand the FOCAL state whose partial path has the fewest conflicts with
//               the other robots' current paths (ties: smaller f). Returns the path and
//               f_min as a lower bound on the robot's optimal cost.
//   high level  LB(node) = sum of the robots' lower bounds. FOCAL = nodes whose cost is
//               <= w * min LB. Expand the FOCAL node with the fewest conflicting pairs.
// So ECBS accepts slightly costlier paths (at most w x optimal) that avoid other robots,
// instead of splitting the constraint tree on every conflict.

void CBS::addToTable(ConflictTable& ct, const Path& path, int sign) const {
    for (int t = 0; t <= p_.window; ++t) {
        ct.vertex[vkey(at(path, t), t)] += sign;
        if (t < p_.window) {
            const int a = at(path, t), b = at(path, t + 1);
            if (a != b) ct.mid[mkey(midpoint(a, b), t)] += sign;
        }
    }
}

// Conflicting pairs between one path and the paths in the table (inside the window).
int CBS::pathConflicts(const ConflictTable& ct, const Path& path) const {
    int c = 0;
    for (int t = 0; t <= p_.window; ++t) {
        auto v = ct.vertex.find(vkey(at(path, t), t));
        if (v != ct.vertex.end()) c += v->second;
        if (t < p_.window) {
            const int a = at(path, t), b = at(path, t + 1);
            if (a != b) {
                auto m = ct.mid.find(mkey(midpoint(a, b), t));
                if (m != ct.mid.end()) c += m->second;
            }
        }
    }
    return c;
}

// Number of conflicting pairs inside the window (vertex and same-midpoint moves).
int CBS::countConflicts(const std::vector<std::shared_ptr<const Path>>& paths) const {
    int total = 0;
    std::unordered_map<int, int> occ, mids;
    for (int t = 0; t <= p_.window; ++t) {
        occ.clear();
        for (int i = 0; i < n_; ++i) total += occ[at(*paths[i], t)]++;
        if (t == p_.window) break;
        mids.clear();
        for (int i = 0; i < n_; ++i) {
            const int a = at(*paths[i], t), b = at(*paths[i], t + 1);
            if (a != b) total += mids[midpoint(a, b)]++;
        }
    }
    return total;
}

CBS::LowResult CBS::lowLevelFocal(int i, int start, int goal, const Constraints& cons, const ConflictTable& ct) {
    if (frozen_[i]) return LowResult{Path{start}, 0.0, 0.0, true};
    LowResult r = lowLevelFocalBounded(start, goal, cons, battery_[i], ct);
    if (!r.ok && battery_[i] < kNoBattery) r = lowLevelFocalBounded(start, goal, cons, kNoBattery, ct);
    return r;
}

CBS::LowResult CBS::lowLevelFocalBounded(int start, int goal, const Constraints& cons, double battery,
                                         const ConflictTable& ct) {
    LowResult res;
    const std::vector<double>& h = dist_.costTable(goal);
    if (h[start] >= DistanceTable::kInf || h[start] > battery + 1e-9) return res;

    int goalLast = -1;
    for (const auto& [c, t] : cons.vertexList)
        if (c == goal) goalLast = std::max(goalLast, t);
    // Conflicts are only counted inside the window, so the search runs at least to its end
    // (or to the goal); after that the static shortest path finishes the route.
    const int horizon = std::max(cons.maxT + 1, p_.window);

    struct Node {
        double f, g;
        int conflicts, cell, t;
        long long parent;  // index into nodes, -1 = none
    };
    std::vector<Node> nodes;
    using OpenKey = std::tuple<double, double, long long>;      // f, -g (deeper first), id
    using FocalKey = std::tuple<int, double, double, long long>; // conflicts, f, -g, id
    std::set<OpenKey> open;
    std::set<FocalKey> focal;
    std::unordered_map<long long, double> best;        // state -> best g seen
    std::unordered_set<long long> closed;

    auto push = [&](const Node& n, double bound) {
        const long long id = static_cast<long long>(nodes.size());
        nodes.push_back(n);
        open.insert({n.f, -n.g, id});
        if (n.f <= bound + 1e-9) focal.insert({n.conflicts, n.f, -n.g, id});
    };

    double fmin = h[start];
    best[vkey(start, 0)] = 0.0;
    push(Node{h[start], 0.0, 0, start, 0, -1}, p_.w * fmin);

    while (!focal.empty()) {
        const long long id = std::get<3>(*focal.begin());
        const Node it = nodes[id];
        focal.erase(focal.begin());
        open.erase({it.f, -it.g, id});
        const long long key = vkey(it.cell, it.t);

        if (!closed.count(key) && it.g <= best[key] + 1e-12) {
            closed.insert(key);
            if (it.t >= horizon || (it.cell == goal && goalLast < it.t)) {
                Path rev;
                for (long long s = id; s != -1; s = nodes[s].parent) rev.push_back(nodes[s].cell);
                std::reverse(rev.begin(), rev.end());
                const Path tail = staticCompletion(it.cell, goal);
                rev.insert(rev.end(), tail.begin() + 1, tail.end());
                res.path = std::move(rev);
                res.cost = it.g + h[it.cell];
                res.lb = std::min(fmin, res.cost);
                res.ok = true;
                return res;
            }

            auto expand = [&](int nxt, double cost) {
                if (h[nxt] >= DistanceTable::kInf) return;
                if (cons.vertex.count(vkey(nxt, it.t + 1))) return;
                const bool move = nxt != it.cell;
                if (move && cons.mid.count(mkey(midpoint(it.cell, nxt), it.t))) return;
                const double ng = it.g + cost;
                if (ng + h[nxt] > battery + 1e-9) return;
                const long long nk = vkey(nxt, it.t + 1);
                if (closed.count(nk)) return;
                auto b = best.find(nk);
                if (b != best.end() && ng >= b->second - 1e-12) return;
                best[nk] = ng;
                int c = it.conflicts;
                if (it.t + 1 <= p_.window) {
                    auto v = ct.vertex.find(nk);
                    if (v != ct.vertex.end()) c += v->second;
                    if (move) {
                        auto m = ct.mid.find(mkey(midpoint(it.cell, nxt), it.t));
                        if (m != ct.mid.end()) c += m->second;
                    }
                }
                push(Node{ng + h[nxt], ng, c, nxt, it.t + 1, id}, p_.w * fmin);
            };
            expand(it.cell, p_.waitCost);
            for (int v : grid_.neighbors(it.cell)) expand(v, dist_.moveCost(it.cell, v));
        }

        // The lower bound rose: states that now fall within w * f_min join FOCAL.
        if (open.empty()) break;
        const double newFmin = std::get<0>(*open.begin());
        if (newFmin > fmin + 1e-12) {
            const double oldBound = p_.w * fmin, newBound = p_.w * newFmin;
            for (auto o = open.upper_bound({oldBound + 1e-9, 1e300, 0}); o != open.end(); ++o) {
                const double f = std::get<0>(*o);
                if (f > newBound + 1e-9) break;
                const Node& n = nodes[std::get<2>(*o)];
                focal.insert({n.conflicts, n.f, -n.g, std::get<2>(*o)});
            }
            fmin = newFmin;
        }
    }
    return res;
}

bool CBS::runECBS(const Config& starts, const std::vector<int>& goals, std::vector<Path>& out) {
    auto empty = std::make_shared<const Constraints>();
    auto root = std::make_shared<ECBSNode>();
    root->cons.assign(n_, empty);
    root->paths.assign(n_, nullptr);
    root->costs.assign(n_, 0.0);
    root->lbs.assign(n_, 0.0);
    // Root: plan robots one at a time, each preferring to avoid the paths already planned.
    ConflictTable rootTable;
    for (int i = 0; i < n_; ++i) {
        LowResult r = lowLevelFocal(i, starts[i], goals[i], *empty, rootTable);
        if (!r.ok) return false;
        addToTable(rootTable, r.path);
        root->paths[i] = std::make_shared<const Path>(std::move(r.path));
        root->costs[i] = r.cost;
        root->lbs[i] = r.lb;
    }
    root->cost = std::accumulate(root->costs.begin(), root->costs.end(), 0.0);
    root->lb = std::accumulate(root->lbs.begin(), root->lbs.end(), 0.0);
    root->conflicts = countConflicts(root->paths);

    std::vector<std::shared_ptr<ECBSNode>> open{root};
    long tie = 1;
    int expanded = 0;
    bool solved = false;
    while (!open.empty()) {
        if (expanded >= p_.maxNodes || timeUp()) break;
        double lbMin = kNoBattery;
        for (const auto& n : open) lbMin = std::min(lbMin, n->lb);
        // FOCAL: cost within w * LB_min; pick the fewest conflicts, then the cheaper, then the older.
        size_t pick = open.size();
        for (size_t k = 0; k < open.size(); ++k) {
            const auto& n = open[k];
            if (n->cost > p_.w * lbMin + 1e-9) continue;
            if (pick == open.size()) { pick = k; continue; }
            const auto& b = open[pick];
            if (std::tie(n->conflicts, n->cost, n->tie) < std::tie(b->conflicts, b->cost, b->tie)) pick = k;
        }
        if (pick == open.size()) {  // nothing within the bound (only possible via rounding): take the lowest LB
            pick = 0;
            for (size_t k = 1; k < open.size(); ++k)
                if (open[k]->lb < open[pick]->lb) pick = k;
        }
        std::shared_ptr<ECBSNode> N = open[pick];
        open[pick] = open.back();
        open.pop_back();

        Conflict c;
        if (!findConflict(N->paths, c)) {
            out.clear();
            for (const auto& p : N->paths) out.push_back(*p);
            solved = true;
            break;
        }
        ++expanded;
        // One table of every robot's path in N; each child takes its own robot out of it.
        ConflictTable ct;
        ct.vertex.reserve(2 * n_ * (p_.window + 1));
        ct.mid.reserve(2 * n_ * p_.window);
        for (int k = 0; k < n_; ++k) addToTable(ct, *N->paths[k]);
        for (int agent : {c.i, c.j}) {
            if (frozen_[agent]) continue;
            auto cons = std::make_shared<Constraints>(*N->cons[agent]);
            if (c.vertex) {
                cons->vertex.insert(vkey(c.where, c.t));
                cons->vertexList.push_back({c.where, c.t});
            } else {
                cons->mid.insert(mkey(c.where, c.t));
            }
            cons->maxT = std::max(cons->maxT, c.t);
            addToTable(ct, *N->paths[agent], -1);
            LowResult r = lowLevelFocal(agent, starts[agent], goals[agent], *cons, ct);
            const int oldPairs = pathConflicts(ct, *N->paths[agent]);
            const int newPairs = r.ok ? pathConflicts(ct, r.path) : 0;
            addToTable(ct, *N->paths[agent], +1);
            if (!r.ok) continue;
            auto child = std::make_shared<ECBSNode>(*N);
            child->cons[agent] = cons;
            child->paths[agent] = std::make_shared<const Path>(std::move(r.path));
            child->cost += r.cost - child->costs[agent];
            child->lb += r.lb - child->lbs[agent];
            child->costs[agent] = r.cost;
            child->lbs[agent] = r.lb;
            child->conflicts = N->conflicts - oldPairs + newPairs;
            child->tie = tie++;
            open.push_back(child);
        }
    }
    expandedTotal_ += expanded;
    return solved;
}
