#include "simulator.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace {
const char* stateName(RobotState s) {
    switch (s) {
        case RobotState::ToTask: return "to_task";
        case RobotState::ToCharger: return "to_charger";
        case RobotState::Queued: return "queued";
        case RobotState::Charging: return "charging";
        case RobotState::Done: return "done";
        case RobotState::Dead: return "dead";
    }
    return "?";
}
}  // namespace

Simulator::Simulator(const Grid& grid, DistanceTable& dist, MAPFPlanner& planner, SimParams params)
    : grid_(grid),
      dist_(dist),
      planner_(planner),
      p_(std::move(params)),
      queue_(grid.size()),
      spotOwner_(grid.size(), -1),
      chargerDist_(grid.size(), DistanceTable::kInf),
      isPickup_(grid.size(), 0),
      nearShelf_(grid.size(), 0) {
    for (int c : grid_.chargers)
        for (int id = 0; id < grid_.size(); ++id)
            chargerDist_[id] = std::min(chargerDist_[id], dist_.get(c, id));
    for (int id : grid_.pickups) isPickup_[id] = 1;
    for (int id = 0; id < grid_.size(); ++id)
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx) {
                const int x = grid_.xOf(id) + dx, y = grid_.yOf(id) + dy;
                if (grid_.inBounds(x, y) && !grid_.passable(grid_.index(x, y))) nearShelf_[id] = 1;
            }
}

void Simulator::addRobot(int start, const std::vector<int>& tasks, double battery) {
    Robot r;
    r.id = static_cast<int>(robots_.size());
    r.pos = r.start = start;
    r.tasks.assign(tasks.begin(), tasks.end());
    r.totalTasks = static_cast<int>(tasks.size());
    r.battery = battery < 0.0 ? p_.batteryCapacity : std::min(battery, p_.batteryCapacity);
    taskRng_.emplace_back(p_.taskSeed * 1000003u + static_cast<unsigned>(r.id) * 7919u + 1u);
    // A robot that starts on a free charger owns it until it leaves for a task.
    if (grid_.cells[start] == Cell::Charger && queue_[start].empty()) {
        queue_[start].push_back(r.id);
        r.charger = start;
    }
    robots_.push_back(r);
}

std::string Simulator::xy(int cell) const {
    std::ostringstream s;
    s << '(' << grid_.xOf(cell) << ',' << grid_.yOf(cell) << ')';
    return s.str();
}

void Simulator::resetProgress(Robot& r) {
    r.bestDist = dist_.cost(r.goal, r.pos);
    r.lastProgress = t_;
    r.stallFlagged = false;
}

// ---------------------------------------------------------------- charger queues
//
// queue_[c] lists the robots using charger c, first come first served. The
// front robot owns it: it is driving there (ToCharger), charging, or parked on
// it (Done). Everyone behind it is Queued and waits on a claimed cell nearby.

// Steps of charging needed to go from `battery` to full.
// Battery a robot uses driving from `from` to `to` along the cheapest path.
double Simulator::tripBattery(int to, int from) const {
    return dist_.cost(to, from) * p_.moveCost;
}

int Simulator::chargeSteps(double battery) const {
    const double missing = p_.batteryCapacity - battery;
    return missing <= 0.0 ? 0 : static_cast<int>(std::ceil(missing / p_.chargeRate));
}

// Battery used by waiting `steps` steps off a charger (rounded up, to be safe).
double Simulator::waitBattery(int steps) const {
    if (steps <= 0) return 0.0;
    return std::ceil(static_cast<double>(steps) / p_.waitStepsPerCost) * p_.waitCost;
}

// Expected steps from now until charger c is free for robot `self`: each robot
// ahead of it in the queue (everyone, if it is not in this queue) drives in,
// then charges to full.
int Simulator::availableIn(int c, int self) const {
    int t = 0;
    for (int id : queue_[c]) {
        if (id == self) break;
        const Robot& q = robots_[id];
        if (q.state == RobotState::Done) { t = std::max(t, 1); continue; }  // parked: makes room
        const int travel = dist_.get(c, q.pos);
        t = std::max(t, travel) + chargeSteps(q.battery - tripBattery(c, q.pos));
    }
    return t;
}

// What charging at c costs robot r if it sets off from `from` in `delay` steps.
Simulator::ChargeOption Simulator::evalCharger(const Robot& r, int c, int from, int delay) const {
    ChargeOption o;
    o.charger = c;
    o.travel = dist_.get(c, from);
    if (o.travel >= DistanceTable::kInf) { o.cost = DistanceTable::kInf; return o; }
    o.wait = std::max(0, availableIn(c, r.id) - delay - o.travel);
    o.travelCost = tripBattery(c, from);
    o.cost = o.travelCost + waitBattery(o.wait);
    return o;
}

// The charger that uses the least battery to reach and wait for.
Simulator::ChargeOption Simulator::cheapestCharger(const Robot& r, int from, int delay) const {
    ChargeOption best;
    best.cost = DistanceTable::kInf;
    for (int c : grid_.chargers) {
        const ChargeOption o = evalCharger(r, c, from, delay);
        if (o.cost < best.cost || (o.cost == best.cost && o.travel < best.travel)) best = o;
    }
    return best;
}

// The charger where robot r can start charging soonest, among those its battery
// covers with the reserve to spare. If none does, the cheapest one.
Simulator::ChargeOption Simulator::chooseCharger(const Robot& r) const {
    ChargeOption best;
    int bestStart = DistanceTable::kInf;
    for (int c : grid_.chargers) {
        const ChargeOption o = evalCharger(r, c, r.pos, 0);
        if (o.cost + p_.returnReserve > r.battery) continue;
        const int start = o.travel + o.wait;
        if (start < bestStart || (start == bestStart && o.cost < best.cost)) { best = o; bestStart = start; }
    }
    return best.charger != -1 ? best : cheapestCharger(r, r.pos, 0);
}

// Front of the queue: drive onto the charger (or start charging if already on it).
void Simulator::headToCharger(Robot& r) {
    releaseSpot(r);
    r.goal = r.charger;
    if (r.state == RobotState::Done) return;  // parking on it
    if (r.pos == r.charger) {
        if (r.state != RobotState::Charging) ++r.charges;
        r.state = RobotState::Charging;
    } else {
        r.state = RobotState::ToCharger;
    }
    resetProgress(r);
}

void Simulator::joinQueue(Robot& r, int c) {
    leaveQueue(r);
    std::deque<int>& q = queue_[c];
    // A finished robot parked here gives the charger up to anyone who needs it.
    if (r.state != RobotState::Done && !q.empty() && robots_[q.front()].state == RobotState::Done) {
        Robot& parked = robots_[q.front()];
        if (p_.verbose)
            std::printf("[t=%4d] robot %d: leaving charger %s for robot %d\n",
                        t_, parked.id, xy(c).c_str(), r.id);
        goPark(parked);
    }
    q.push_back(r.id);
    r.charger = c;
    if (q.front() == r.id) {
        headToCharger(r);
        return;
    }
    r.state = RobotState::Queued;
    const int spot = claimSpot(r, c, p_.waitClearance);
    r.goal = spot != -1 ? spot : r.pos;
    resetProgress(r);
}

// Leave whatever queue r is in. If r was at the front, the next robot is moved
// up immediately, so it heads in while r is still driving off.
void Simulator::leaveQueue(Robot& r) {
    releaseSpot(r);
    if (r.charger == -1) return;
    const int c = r.charger;
    r.charger = -1;
    std::deque<int>& q = queue_[c];
    const bool wasFront = !q.empty() && q.front() == r.id;
    q.erase(std::remove(q.begin(), q.end(), r.id), q.end());
    if (wasFront && !q.empty()) {
        Robot& next = robots_[q.front()];
        headToCharger(next);
        if (p_.verbose)
            std::printf("[t=%4d] robot %d: charger %s is free, moving in\n", t_, next.id, xy(c).c_str());
    }
}

// Claim the free cell closest to `near` that no other robot has claimed, is at
// least `clearance` steps from every charger (so waiting and parked robots don't
// block the charging bays), and is out in the open: not a task location and not
// next to a shelf, so it is not in an aisle where traffic would keep pushing
// the robot around.
int Simulator::claimSpot(Robot& r, int near, int clearance) {
    releaseSpot(r);
    int best = -1, bestDist = DistanceTable::kInf;
    for (int id = 0; id < grid_.size(); ++id) {
        if (grid_.cells[id] != Cell::Free || isPickup_[id] || nearShelf_[id] || spotOwner_[id] != -1) continue;
        if (chargerDist_[id] < clearance) continue;
        const int d = dist_.get(near, id);
        if (d < bestDist) { best = id; bestDist = d; }
    }
    if (best != -1) {
        spotOwner_[best] = r.id;
        r.spot = best;
    }
    return best;
}

void Simulator::releaseSpot(Robot& r) {
    if (r.spot != -1) spotOwner_[r.spot] = -1;
    r.spot = -1;
}

// Finished robot with no free charger: park out of the way.
void Simulator::goPark(Robot& r) {
    leaveQueue(r);
    const int spot = claimSpot(r, r.pos, p_.parkClearance);
    r.goal = spot != -1 ? spot : r.pos;
    resetProgress(r);
}

// A queued robot whose battery is about to run out can't wait its turn. If the
// robot using its charger has plenty of battery, that robot gives way: the
// critical robot moves to the front and heads in now, and the other robot
// re-plans (back to its task if it has enough battery, otherwise it queues again).
void Simulator::yieldIfCritical(Robot& r) {
    const int c = r.charger;
    std::deque<int>& q = queue_[c];
    if (q.empty() || q.front() == r.id) return;
    const double toCharger = tripBattery(c, r.pos);
    if (r.battery >= toCharger + p_.criticalReserve) return;
    Robot& front = robots_[q.front()];
    if (front.state == RobotState::Done) return;  // it moves off by itself
    if (front.battery < p_.yieldAbove || front.battery < r.battery + p_.yieldGap) return;
    // Put r right behind the front robot, so it is next when that robot leaves.
    q.erase(std::remove(q.begin(), q.end(), r.id), q.end());
    q.insert(q.begin() + 1, r.id);
    if (p_.verbose)
        std::printf("[t=%4d] robot %d (battery %.0f) gives charger %s to robot %d (battery %.0f)\n",
                    t_, front.id, front.battery, xy(c).c_str(), r.id, r.battery);
    assignNext(front);  // leaves the queue one way or another, which moves r up
}

// ---------------------------------------------------------------- goals

// Pick the robot's next goal. The next task is accepted if the battery covers
// "here -> task", then the cheapest charge after it (moves + expected queue
// wait), plus a margin. Otherwise the robot queues at the charger where it can
// start charging soonest. A task is skipped only if even a full battery,
// starting from that charger, is not enough. (The margin is only an estimate:
// PIBT can push a robot around. checkReturn() makes sure it gets back in time.)
// Lifelong mode: give the robot its next random task when it has none.
void Simulator::refillTasks(Robot& r) {
    if (!p_.lifelong || !r.tasks.empty() || grid_.pickups.empty()) return;
    std::uniform_int_distribution<size_t> pick(0, grid_.pickups.size() - 1);
    int g = grid_.pickups[pick(taskRng_[r.id])];
    if (g == r.pos && grid_.pickups.size() > 1) g = grid_.pickups[pick(taskRng_[r.id])];
    r.tasks.push_back(g);
    ++r.totalTasks;
}

void Simulator::assignNext(Robot& r) {
    // (In lifelong mode the list never runs out; the cap only guards against a
    // robot that can reach no task at all.)
    for (int tries = 0; (refillTasks(r), !r.tasks.empty()) && tries < 1000; ++tries) {
        const int task = r.tasks.front();
        // Turned back from this task to charge too often: the estimate says it is
        // in range, but in practice the battery never lasts. Skip it.
        if (r.taskAborts >= p_.maxTaskAborts) {
            std::printf("[t=%4d] robot %d: turned back from task %s %d times, skipped\n",
                        t_, r.id, xy(task).c_str(), r.taskAborts);
            r.tasks.pop_front();
            ++r.tasksSkipped;
            r.taskAborts = 0;
            continue;
        }
        const int toTask = dist_.get(task, r.pos);
        const ChargeOption after = toTask >= DistanceTable::kInf ? ChargeOption{}
                                                                 : cheapestCharger(r, task, toTask);
        if (toTask >= DistanceTable::kInf || after.charger == -1 || after.travel >= DistanceTable::kInf) {
            std::printf("[t=%4d] robot %d: task %s unreachable, skipped\n", t_, r.id, xy(task).c_str());
            r.tasks.pop_front();
            ++r.tasksSkipped;
            continue;
        }
        const double need = tripBattery(task, r.pos) + after.cost + p_.batteryMargin;
        // A full robot goes anyway: charging more can't help, and checkReturn() still protects it.
        if (r.battery >= need || r.battery >= p_.batteryCapacity) {
            leaveQueue(r);
            r.state = RobotState::ToTask;
            r.goal = task;
            resetProgress(r);
            return;
        }

        // Not enough battery from here: charge first. Would a full charge there do?
        const ChargeOption dock = chooseCharger(r);
        const double dockToTask = dock.charger < 0 ? DistanceTable::kInf : tripBattery(task, dock.charger);
        const double needFull = dockToTask + after.travelCost + p_.batteryMargin;
        if (needFull > p_.batteryCapacity) {
            std::printf("[t=%4d] robot %d: task %s needs %.0f battery > capacity, skipped\n",
                        t_, r.id, xy(task).c_str(), needFull);
            r.tasks.pop_front();
            ++r.tasksSkipped;
            continue;
        }
        r.state = RobotState::ToCharger;
        joinQueue(r, dock.charger);
        if (p_.verbose)
            std::printf("[t=%4d] robot %d: battery %.0f < %.0f needed, going to charger %s "
                        "(%d steps, ~%d waiting)\n",
                        t_, r.id, r.battery, need, xy(dock.charger).c_str(), dock.travel, dock.wait);
        return;
    }

    // List done. If the battery is low, charge first (through the normal queue, at
    // charging priority); this comes back here once the robot is full.
    if (r.battery < p_.parkCharge) {
        const ChargeOption dock = chooseCharger(r);
        if (dock.charger != -1) {
            r.state = RobotState::ToCharger;
            joinQueue(r, dock.charger);
            if (p_.verbose)
                std::printf("[t=%4d] robot %d: list done, battery %.0f, charging at %s before parking\n",
                            t_, r.id, r.battery, xy(dock.charger).c_str());
            return;
        }
    }
    // Then park on the closest charger nobody is using, if the battery reaches it
    // with the full margin to spare (it travels at normal priority, so it may be
    // pushed around); otherwise on a parking cell nearby.
    r.state = RobotState::Done;
    leaveQueue(r);
    int best = -1, bestDist = DistanceTable::kInf;
    for (int c : grid_.chargers) {
        if (!queue_[c].empty()) continue;
        const int d = dist_.get(c, r.pos);
        if (tripBattery(c, r.pos) + p_.batteryMargin > r.battery) continue;
        if (d < bestDist) { best = c; bestDist = d; }
    }
    if (best != -1) joinQueue(r, best);
    else goPark(r);
    resetProgress(r);
}

// Safety check, every step while working on a task: if the battery would not
// cover the cheapest charge (moves + expected queue wait, plus a small reserve),
// drop the task for now (it stays first in the list) and queue at that charger.
// From then on the robot is urgent, so the planner puts it ahead of everyone.
void Simulator::checkReturn(Robot& r) {
    const ChargeOption o = cheapestCharger(r, r.pos, 0);
    if (o.charger == -1 || r.battery >= o.cost + p_.returnReserve) return;
    ++r.taskAborts;
    r.state = RobotState::ToCharger;
    joinQueue(r, o.charger);
    if (p_.verbose)
        std::printf("[t=%4d] robot %d: battery %.0f, only just enough for charger %s "
                    "(%d steps, ~%d waiting); pausing task %s to charge\n",
                    t_, r.id, r.battery, xy(o.charger).c_str(), o.travel, o.wait,
                    xy(r.tasks.front()).c_str());
}

// A robot that owns a charger (driving to it or charging) but is standing on a
// different charger cell takes that one instead when it can: if nobody is using
// it, or if its owner is standing on this robot's charger (the two swap). Without
// the swap, two robots on each other's chargers in a dead end (a bay partly
// blocked by dead robots) can never trade places.
void Simulator::adoptChargerUnderfoot() {
    for (Robot& a : robots_) {
        const bool owns = a.state == RobotState::ToCharger || a.state == RobotState::Charging;
        if (!owns || a.charger == -1 || a.pos == a.charger || grid_.cells[a.pos] != Cell::Charger) continue;
        const int here = a.pos, mine = a.charger;
        std::deque<int>& q = queue_[here];
        if (q.empty()) {
            if (p_.verbose)
                std::printf("[t=%4d] robot %d: charger %s is free and under it, switching from %s\n",
                            t_, a.id, xy(here).c_str(), xy(mine).c_str());
            joinQueue(a, here);  // front of an empty queue: starts charging here
            continue;
        }
        Robot& b = robots_[q.front()];
        const bool bOwns = b.state == RobotState::ToCharger || b.state == RobotState::Charging;
        if (!bOwns || b.pos != mine || queue_[mine].empty() || queue_[mine].front() != a.id) continue;
        queue_[mine].front() = b.id;
        q.front() = a.id;
        a.charger = here;
        b.charger = mine;
        headToCharger(a);
        headToCharger(b);
        if (p_.verbose)
            std::printf("[t=%4d] robots %d and %d: standing on each other's chargers, swapping them\n",
                        t_, a.id, b.id);
    }
}

// React to where robots are now: task completed, charger reached, charging done.
void Simulator::updateGoals() {
    adoptChargerUnderfoot();
    for (Robot& r : robots_) {
        switch (r.state) {
            case RobotState::ToTask:
                if (r.pos == r.goal) {
                    r.tasks.pop_front();
                    ++r.tasksDone;
                    r.taskAborts = 0;
                    if (p_.verbose)
                        std::printf("[t=%4d] robot %d: reached goal %d/%d at %s (battery %.0f)\n",
                                    t_, r.id, r.tasksDone, r.totalTasks, xy(r.pos).c_str(), r.battery);
                    assignNext(r);
                } else {
                    checkReturn(r);
                }
                break;
            case RobotState::ToCharger:
                if (r.pos == r.charger) {
                    r.state = RobotState::Charging;
                    ++r.charges;
                    if (p_.verbose)
                        std::printf("[t=%4d] robot %d: docked at charger %s, charging (battery %.0f)\n",
                                    t_, r.id, xy(r.charger).c_str(), r.battery);
                }
                break;
            case RobotState::Queued: {
                ++r.queuedSteps;  // moved up by leaveQueue() when its turn comes
                yieldIfCritical(r);
                if (r.state != RobotState::Queued) break;  // it was moved to the front
                // Change queue if another charger would let it start clearly sooner.
                const ChargeOption here = evalCharger(r, r.charger, r.pos, 0);
                const ChargeOption best = chooseCharger(r);
                if (best.charger != -1 && best.charger != r.charger &&
                    best.travel + best.wait + p_.switchGain <= here.travel + here.wait) {
                    if (p_.verbose)
                        std::printf("[t=%4d] robot %d: switching from charger %s (~%d steps) to %s (~%d steps)\n",
                                    t_, r.id, xy(r.charger).c_str(), here.travel + here.wait,
                                    xy(best.charger).c_str(), best.travel + best.wait);
                    r.state = RobotState::ToCharger;
                    joinQueue(r, best.charger);
                }
                break;
            }
            case RobotState::Charging:
                // Only charges while actually on the dock (it can be pushed off briefly).
                if (r.pos == r.charger) {
                    r.battery = std::min(p_.batteryCapacity, r.battery + p_.chargeRate);
                    if (r.battery >= p_.batteryCapacity) {
                        if (p_.verbose)
                            std::printf("[t=%4d] robot %d: fully charged\n", t_, r.id);
                        assignNext(r);
                    }
                }
                break;
            case RobotState::Dead:
                break;
            case RobotState::Done:
                if (r.pos == r.charger) r.battery = std::min(p_.batteryCapacity, r.battery + p_.chargeRate);
                if (r.pos == r.goal && r.finishTime < 0) {
                    r.finishTime = t_;
                    if (p_.verbose)
                        std::printf("[t=%4d] robot %d: all goals done, parked at %s\n",
                                    t_, r.id, xy(r.pos).c_str());
                }
                break;
        }
    }
}

bool Simulator::allFinished() const {
    for (const Robot& r : robots_) {
        if (r.state == RobotState::Dead) continue;
        if (r.state != RobotState::Done || r.pos != r.goal) return false;
    }
    return true;
}

// Independent safety check of the planner's output.
bool Simulator::validate(const Config& from, const Config& to, std::string* why) const {
    if (to.size() != from.size()) { *why = "planner returned wrong number of robots"; return false; }
    std::vector<int> occNow(grid_.size(), -1), occNext(grid_.size(), -1);
    for (size_t i = 0; i < from.size(); ++i) occNow[from[i]] = static_cast<int>(i);
    for (size_t i = 0; i < to.size(); ++i) {
        const int v = to[i];
        std::ostringstream s;
        if (v < 0 || v >= grid_.size() || !grid_.passable(v)) {
            s << "robot " << i << " commanded into an invalid cell";
            *why = s.str();
            return false;
        }
        const auto& nb = grid_.neighbors(from[i]);
        if (v != from[i] && std::find(nb.begin(), nb.end(), v) == nb.end()) {
            s << "robot " << i << " jumped from " << xy(from[i]) << " to " << xy(v);
            *why = s.str();
            return false;
        }
        if (occNext[v] != -1) {
            s << "vertex conflict: robots " << occNext[v] << " and " << i << " both at " << xy(v);
            *why = s.str();
            return false;
        }
        occNext[v] = static_cast<int>(i);
        const int j = occNow[v];
        if (j != -1 && j != static_cast<int>(i) && to[j] == from[i]) {
            s << "swap conflict: robots " << i << " and " << j << " swapped " << xy(from[i]) << " <-> " << xy(v);
            *why = s.str();
            return false;
        }
    }
    // Dead robots must not move.
    for (size_t i = 0; i < from.size(); ++i) {
        if (robots_[i].state == RobotState::Dead && to[i] != from[i]) {
            *why = "dead robot " + std::to_string(i) + " was moved";
            return false;
        }
    }
    // Crossing conflict: two diagonal moves across the same 2x2 square. Only
    // robots that start on one of the two corner cells can cross robot i.
    for (size_t i = 0; i < from.size(); ++i) {
        if (!grid_.isDiagonal(from[i], to[i])) continue;
        const int corners[2] = {grid_.index(grid_.xOf(to[i]), grid_.yOf(from[i])),
                                grid_.index(grid_.xOf(from[i]), grid_.yOf(to[i]))};
        for (int corner : corners) {
        const int k = occNow[corner];
        if (k != -1 && grid_.crosses(from[i], to[i], from[k], to[k])) {
            std::ostringstream s;
            s << "crossing conflict: robots " << i << " (" << xy(from[i]) << " -> " << xy(to[i])
              << ") and " << k << " (" << xy(from[k]) << " -> " << xy(to[k]) << ")";
            *why = s.str();
            return false;
        }
        }
    }
    return true;
}

void Simulator::checkProgress(Robot& r) {
    const double d = dist_.cost(r.goal, r.pos);
    if (d < r.bestDist || d == 0) {  // sitting on the goal counts as progress
        r.bestDist = d;
        r.lastProgress = t_;
        return;
    }
    const bool resting = r.state == RobotState::Charging || r.state == RobotState::Queued ||
                         r.state == RobotState::Done;
    if (!resting && d > 0 && !r.stallFlagged && t_ - r.lastProgress >= p_.stallWarnSteps) {
        r.stallFlagged = true;
        ++r.stalls;
        std::printf("[t=%4d] WARNING robot %d: no progress toward %s for %d steps (possible deadlock)\n",
                    t_, r.id, xy(r.goal).c_str(), t_ - r.lastProgress);
    }
}

void Simulator::writeCsv() {
    if (!csv_) return;
    for (const Robot& r : robots_) {
        csv_ << t_ << ',' << r.id << ',' << grid_.xOf(r.pos) << ',' << grid_.yOf(r.pos) << ','
             << grid_.xOf(r.goal) << ',' << grid_.yOf(r.goal) << ',' << stateName(r.state) << ','
             << std::fixed << std::setprecision(1) << r.battery << ',' << r.tasksDone << '\n';
    }
}

bool Simulator::run() {
    if (!p_.csvPath.empty()) {
        const std::filesystem::path path(p_.csvPath);
        if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
        csv_.open(p_.csvPath);
        csv_ << "t,robot,x,y,goal_x,goal_y,state,battery,tasks_done\n";
    }

    t_ = 0;
    for (Robot& r : robots_) assignNext(r);
    writeCsv();

    while (true) {
        updateGoals();
        if (allFinished()) { finished_ = true; break; }
        if (t_ >= p_.maxSteps) break;

        Config cur(robots_.size()), goals(robots_.size());
        std::vector<char> urgent(robots_.size());
        for (size_t i = 0; i < robots_.size(); ++i) {
            const Robot& r = robots_[i];
            cur[i] = r.pos;
            goals[i] = r.goal;
            // Urgency levels (a higher level always goes first):
            // 3: charging on its charger with an almost empty battery: never pushed.
            // 2: in a charging bay: charging on its charger, moving into its
            //    charger (within bayReach steps), or leaving a charger cell. Robots
            //    entering or leaving are planned before the charging ones, so they
            //    can push a charging robot aside to get through the bay.
            // 1: needs to charge: heading there, queued, or pushed off its charger.
            //    A pushed-off robot drops to this level, so it can't push back;
            //    that stops robots chasing each other round the bay.
            // 0: everyone else.
            const bool onCharger = grid_.cells[r.pos] == Cell::Charger;
            const bool charging = r.state == RobotState::Charging && r.pos == r.charger;
            const bool entering = r.state == RobotState::ToCharger && dist_.get(r.charger, r.pos) <= p_.bayReach;
            const bool leaving = onCharger && r.pos != r.charger && r.state != RobotState::Charging;
            if (r.state == RobotState::Dead) urgent[i] = MAPFPlanner::kFrozen;
            else if (charging && r.battery < p_.noPushBelow) urgent[i] = 3;
            else if (charging || entering || leaving) urgent[i] = 2;
            else if (r.state == RobotState::ToCharger || r.state == RobotState::Queued ||
                     r.state == RobotState::Charging) urgent[i] = 1;
            else urgent[i] = 0;
        }

        std::vector<double> battery(robots_.size());
        for (size_t i = 0; i < robots_.size(); ++i) battery[i] = robots_[i].battery / p_.moveCost;
        planner_.setBatteries(battery);
        const auto planStart = std::chrono::steady_clock::now();
        const Config next = planner_.step(cur, goals, urgent);
        const double planSecs =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - planStart).count();
        planSeconds_ += planSecs;
        planMaxSeconds_ = std::max(planMaxSeconds_, planSecs);
        ++planCalls_;

        std::string why;
        if (!validate(cur, next, &why)) {
            std::printf("[t=%4d] ERROR planner %s produced an invalid step: %s\n",
                        t_, planner_.name().c_str(), why.c_str());
            return false;
        }

        ++t_;
        std::vector<int> died;
        for (size_t i = 0; i < robots_.size(); ++i) {
            Robot& r = robots_[i];
            if (r.state == RobotState::Dead) continue;
            const bool moved = next[i] != r.pos;
            const int prev = r.pos;
            r.pos = next[i];
            if (moved) {
                ++r.moves;
                if (p_.drain) r.battery -= grid_.isDiagonal(prev, r.pos) ? p_.diagMoveCost : p_.moveCost;
            } else if (grid_.cells[r.pos] != Cell::Charger && r.state != RobotState::Done) {
                // Waiting off a charging station: every waitStepsPerCost steps cost waitCost.
                // (A finished robot sitting still is switched off and uses nothing.)
                if (++r.waitSteps >= p_.waitStepsPerCost) {
                    r.waitSteps = 0;
                    if (p_.drain) r.battery -= p_.waitCost;
                }
            }
            // Out of battery: dead, unless it is on its own charger, either just
            // arriving or already plugged in (it charges from the next step on).
            if (r.battery <= 0.0) {
                r.battery = 0.0;
                const bool plugged = (r.state == RobotState::ToCharger || r.state == RobotState::Charging) &&
                                     r.pos == r.charger;
                if (!plugged) died.push_back(r.id);
            }
            for (const auto& [id, at] : p_.kills)
                if (id == r.id && at == t_ && (died.empty() || died.back() != r.id)) died.push_back(r.id);
            checkProgress(r);
        }
        for (int id : died) {
            Robot& r = robots_[id];
            kill(r, r.battery <= 0.0 ? "battery depleted" : "breakdown (--kill)");
        }
        if (!died.empty()) replanAfterDeath();
        writeCsv();

        if (p_.showEvery > 0 && t_ % p_.showEvery == 0) printMap(std::cout);
    }
    if (p_.lifelong) return deaths_ == 0;  // runs to maxSteps by design
    return finished_ && deaths_ == 0;
}

// Robot r stops for good where it is. Its cell becomes an obstacle for path
// planning, it leaves its charger queue (the next robot moves up), and its
// remaining goals are lost.
void Simulator::kill(Robot& r, const char* cause) {
    leaveQueue(r);
    releaseSpot(r);
    r.state = RobotState::Dead;
    r.goal = r.pos;
    r.deathTime = t_;
    ++deaths_;
    dist_.block(r.pos);
    std::printf("[t=%4d] ROBOT %d DIED at %s: %s, battery %.1f, %zu goal(s) lost\n",
                t_, r.id, xy(r.pos).c_str(), cause, r.battery, r.tasks.size());
}

// After a death the map has a new obstacle. Robots whose charger, waiting or
// parking cell, or task is now blocked or cut off choose again; everyone's
// progress tracking restarts, since path costs changed.
void Simulator::replanAfterDeath() {
    auto unreachable = [&](int goal, int from) { return dist_.get(goal, from) >= DistanceTable::kInf; };
    for (Robot& r : robots_) {
        if (r.state == RobotState::Dead) continue;
        if (r.charger != -1 && unreachable(r.charger, r.pos)) {
            if (p_.verbose)
                std::printf("[t=%4d] robot %d: charger %s is blocked, choosing again\n",
                            t_, r.id, xy(r.charger).c_str());
            leaveQueue(r);
            if (r.state == RobotState::Done) goPark(r);
            else assignNext(r);  // takes its task if it can afford it, else queues elsewhere
        } else if (r.spot != -1 && unreachable(r.spot, r.pos)) {
            if (r.state == RobotState::Queued) {
                const int spot = claimSpot(r, r.charger, p_.waitClearance);
                r.goal = spot != -1 ? spot : r.pos;
            } else {
                goPark(r);
            }
        } else if (r.state == RobotState::ToTask && unreachable(r.goal, r.pos)) {
            if (p_.verbose)
                std::printf("[t=%4d] robot %d: task %s is blocked\n", t_, r.id, xy(r.goal).c_str());
            assignNext(r);  // skips the unreachable task
        }
        resetProgress(r);
    }
}

void Simulator::printMap(std::ostream& os) const {
    std::vector<char> buf(grid_.size());
    for (int id = 0; id < grid_.size(); ++id) buf[id] = static_cast<char>(grid_.cells[id]);
    for (const Robot& r : robots_) {
        if (r.state == RobotState::ToTask && buf[r.goal] != '@') buf[r.goal] = '*';
    }
    for (const Robot& r : robots_) {
        buf[r.pos] = r.id < 10 ? static_cast<char>('0' + r.id) : static_cast<char>('A' + (r.id - 10) % 26);
    }
    os << "t = " << t_ << "   (digits = robots, * = current task goals, C = chargers, @ = shelves)\n";
    for (int y = 0; y < grid_.height; ++y) {
        for (int x = 0; x < grid_.width; ++x) os << buf[grid_.index(x, y)];
        os << '\n';
    }
    os << '\n';
}

void Simulator::printReport(std::ostream& os) const {
    int done = 0, total = 0, moves = 0, stalls = 0, skipped = 0, queued = 0, lost = 0;
    for (const Robot& r : robots_) {
        if (r.state == RobotState::Dead) lost += static_cast<int>(r.tasks.size());
        done += r.tasksDone;
        total += r.totalTasks;
        moves += r.moves;
        stalls += r.stalls;
        skipped += r.tasksSkipped;
        queued += r.queuedSteps;
    }
    os << "\n=== RESULT (" << planner_.name() << ") ===\n";
    if (p_.lifelong)
        os << "mode                : lifelong, endless random tasks, " << t_ << " steps\n"
           << "goals completed     : " << done << "\n";
    else
        os << "all robots finished : " << (finished_ && deaths_ == 0 ? "yes" : "no") << "\n";
    os << "robots died         : " << deaths_ << "\n";
    if (deaths_ > 0 && !p_.lifelong)
        os << "survivors finished  : " << (finished_ ? "yes" : "no") << "\n";
    os << "makespan (steps)    : " << t_ << "\n";
    os << "goals reached       : " << done << " / " << total;
    if (p_.lifelong) os << "  (the rest were in progress at the end)";
    if (skipped) os << "  (" << skipped << " skipped)";
    if (lost) os << "  (" << lost << " lost with dead robots)";
    os << "\n";
    os << "throughput          : " << std::fixed << std::setprecision(3)
       << (t_ > 0 ? static_cast<double>(done) / t_ : 0.0) << " goals/step\n";
    os << "total moves         : " << moves << "\n";
    os << "steps spent queued  : " << queued << "\n";
    os << "stall warnings      : " << stalls << "\n";
    os << "planning time       : " << std::setprecision(1) << 1000.0 * planSeconds_ << " ms total, "
       << std::setprecision(3) << (planCalls_ ? 1000.0 * planSeconds_ / planCalls_ : 0.0) << " ms avg / "
       << std::setprecision(3) << 1000.0 * planMaxSeconds_ << " ms max per step (" << planCalls_
       << " steps)\n\n";
    os << " id  start     goals   moves  charges  battery  finished_at  stalls\n";
    // finished_at shows "died N" for a robot that died at step N.
    for (const Robot& r : robots_) {
        std::ostringstream start;
        start << '(' << grid_.xOf(r.start) << ',' << grid_.yOf(r.start) << ')';
        os << std::setw(3) << r.id << "  " << std::left << std::setw(9) << start.str() << std::right
           << std::setw(3) << r.tasksDone << '/' << std::left << std::setw(4) << r.totalTasks << std::right
           << std::setw(6) << r.moves << std::setw(9) << r.charges
           << std::setw(9) << std::setprecision(0) << r.battery
           << std::setw(13)
           << (r.deathTime >= 0 ? "died " + std::to_string(r.deathTime) : std::to_string(r.finishTime))
           << std::setw(8) << r.stalls << '\n';
    }
}
