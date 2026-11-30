#pragma once
// Lifelong warehouse simulation: each robot works through its own goal list,
// recharges when the battery would not last, and parks when its list is done.
//
// Chargers are shared through queues. Each charger has a first-come-first-served
// queue; the robot at the front owns it (driving there, charging, or parked on
// it after finishing its list). Robots behind wait on a nearby free cell in the
// open. A robot that needs to charge picks the charger where it can start
// charging soonest (travel + expected wait) that its battery covers. When the
// front robot leaves, the next one is moved up in the same step and heads
// straight in. A queued robot switches to another charger if it would start
// clearly sooner there, and one that is about to run out takes the turn of the
// robot ahead of it if that robot has battery to spare. A finished robot parked
// on a charger leaves for a parking cell as soon as someone needs that charger.
//
// Every step, a robot on a task checks it can still afford the cheapest charger
// (moves + expected waiting); if not, it pauses the task and goes to charge.
// Robots that need to charge get a higher planner priority than everyone else,
// and robots moving through a charging bay a higher one still (see run()).
//
// A robot whose battery reaches 0% dies (unless it has just arrived on its own
// charger): it stops for good and becomes an obstacle, and its remaining goals
// are lost. The fleet knows where it died, so paths are re-planned around that
// cell, and robots whose task, charger or waiting cell is now blocked or cut off
// pick another. --kill ID@T makes a robot break down on purpose, for testing.

#include <deque>
#include <fstream>
#include <random>
#include <utility>
#include <ostream>
#include <string>
#include <vector>

#include "grid.h"
#include "mapf_planner.h"

struct SimParams {
    int maxSteps = 3000;
    // Battery is in percent. A straight move costs 1%, a diagonal move 1.5%.
    // Waiting is tracked per robot:
    // every `waitStepsPerCost` waited steps cost `waitCost`. Steps spent on a
    // charging station are not counted as waiting. Charging adds `chargeRate`
    // per step while the robot is on its charger.
    double batteryCapacity = 100.0;  // a full battery
    double moveCost = 1.0;           // battery used per straight move
    double diagMoveCost = 1.5;       // battery used per diagonal move
    int waitStepsPerCost = 4;        // this many waited steps...
    double waitCost = 1.0;           // ...cost this much battery
    bool drain = true;               // false (--no-battery): moving and waiting use no battery
    double chargeRate = 4.0;         // battery gained per step on its charger
    double batteryMargin = 10.0;     // safety reserve kept when accepting a task
    double returnReserve = 10.0;     // pause a task when battery < cheapest charge trip + this
    double parkCharge = 50.0;        // a robot that finishes its list below this charges before parking
    int bayReach = 2;                // a robot this close to its charger may push charging robots
    double noPushBelow = 20.0;       // ...unless the charging robot's battery is below this
    int switchGain = 3;              // a queued robot changes queue if it would start this much sooner
    double criticalReserve = 3.0;    // a queued robot is critical when battery < trip to charger + this
    double yieldAbove = 25.0;        // the robot using a charger gives way to a critical one if its
    double yieldGap = 20.0;          //   battery is at least yieldAbove and yieldGap more than the critical one's
    int waitClearance = 2;           // queued robots wait at least this far from any charger
    int parkClearance = 3;           // finished robots park at least this far from any charger
    int maxTaskAborts = 3;           // skip a task after turning back to charge from it this many times
    int stallWarnSteps = 40;         // warn if a robot makes no progress this long
    int showEvery = 0;               // print the map every N steps (0 = off)
    bool verbose = true;             // print task/charging events
    std::vector<std::pair<int, int>> kills;  // (robot, step): robot breaks down at that step
    // Lifelong mode: no fixed goal lists. Whenever a robot needs a task it gets a
    // new random pickup cell, drawn from its own random stream (seeded by
    // taskSeed and the robot id), so every planner sees the same task sequence
    // per robot. The run lasts exactly maxSteps steps.
    bool lifelong = false;
    unsigned taskSeed = 1;
    std::string csvPath = "output/trajectory.csv";
};

enum class RobotState { ToTask, ToCharger, Queued, Charging, Done, Dead };

struct Robot {
    int id = 0;
    int pos = 0;
    int start = 0;                   // where it started (for the report)
    int charger = -1;                // charger whose queue it is in, -1 = none
    int spot = -1;                   // cell it has claimed to wait or park on, -1 = none
    std::deque<int> tasks;           // remaining goal points, in order
    int totalTasks = 0;
    int goal = 0;                    // current goal handed to the planner
    RobotState state = RobotState::ToTask;
    double battery = 0.0;
    int waitSteps = 0;               // waited steps not yet charged to the battery
    int taskAborts = 0;              // times it turned back to charge from its current task

    // stats
    int tasksDone = 0;
    int tasksSkipped = 0;
    int moves = 0;
    int charges = 0;
    int queuedSteps = 0;
    int stalls = 0;
    int finishTime = -1;
    int deathTime = -1;              // step it died, -1 = alive

    // stall detection
    double bestDist = 0.0;           // best path cost to the goal so far
    int lastProgress = 0;
    bool stallFlagged = false;
};

class Simulator {
public:
    Simulator(const Grid& grid, DistanceTable& dist, MAPFPlanner& planner, SimParams params);

    // battery < 0 = start full.
    void addRobot(int start, const std::vector<int>& tasks, double battery = -1.0);
    bool run();  // true if every robot finished its list and parked (no deaths)

    void printMap(std::ostream& os) const;
    void printReport(std::ostream& os) const;
    const std::vector<Robot>& robots() const { return robots_; }

private:
    void updateGoals();
    void assignNext(Robot& r);
    // Chargers and queues.
    struct ChargeOption {
        int charger = -1;
        int travel = 0;     // steps to drive there
        int wait = 0;       // expected steps waiting in its queue after arriving
        double travelCost = 0.0;  // battery used by the drive there
        double cost = 0.0;  // battery used by travel + waiting
    };
    double tripBattery(int to, int from) const;
    int chargeSteps(double battery) const;
    double waitBattery(int steps) const;
    int availableIn(int c, int self) const;
    ChargeOption evalCharger(const Robot& r, int c, int from, int delay) const;
    ChargeOption cheapestCharger(const Robot& r, int from, int delay) const;
    ChargeOption chooseCharger(const Robot& r) const;
    void joinQueue(Robot& r, int c);
    void leaveQueue(Robot& r);
    void headToCharger(Robot& r);
    int claimSpot(Robot& r, int near, int clearance);
    void releaseSpot(Robot& r);
    void goPark(Robot& r);
    void yieldIfCritical(Robot& r);
    void checkReturn(Robot& r);
    void refillTasks(Robot& r);
    void kill(Robot& r, const char* cause);
    void adoptChargerUnderfoot();
    void replanAfterDeath();
    void resetProgress(Robot& r);
    void checkProgress(Robot& r);
    bool allFinished() const;
    bool validate(const Config& from, const Config& to, std::string* why) const;
    void writeCsv();
    std::string xy(int cell) const;

    const Grid& grid_;
    DistanceTable& dist_;
    MAPFPlanner& planner_;
    SimParams p_;
    std::vector<Robot> robots_;
    std::vector<std::deque<int>> queue_;  // charger cell -> robot ids; front = owner
    std::vector<int> spotOwner_;          // cell -> robot waiting/parked there, -1 = none
    std::vector<int> chargerDist_;        // cell -> distance to the nearest charger
    std::vector<char> isPickup_;          // cell -> is a task location
    std::vector<char> nearShelf_;         // cell -> a shelf is among its 8 surrounding cells
    std::ofstream csv_;
    int t_ = 0;
    bool finished_ = false;          // every robot still alive finished its list
    int deaths_ = 0;
    std::vector<std::mt19937> taskRng_;   // lifelong mode: one task stream per robot
    // Wall-clock time spent inside planner_.step() (planning only, not simulation).
    double planSeconds_ = 0.0;
    double planMaxSeconds_ = 0.0;
    long planCalls_ = 0;
};
