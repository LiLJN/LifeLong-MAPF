#pragma once
// Common interface so the simulator can run any multi-robot planner.
// Implemented by PIBT (pibt.h), LaCAM (lacam.h) and CBS (cbs.h); pick one with --planner.

#include <string>
#include <vector>

using Config = std::vector<int>;  // Config[i] = cell id of robot i

class MAPFPlanner {
public:
    static constexpr char kFrozen = 4;

    virtual ~MAPFPlanner() = default;
    virtual std::string name() const = 0;
    virtual std::string stats() const { return ""; }  // printed after the run
    // Called before every step() with each robot's battery (percent). Planners
    // that bound paths by battery (CBS) use it; the others ignore it.
    virtual void setBatteries(const std::vector<double>& battery) { (void)battery; }

    // Given every robot's current cell and current goal, return every robot's
    // cell one timestep later. urgent[i] is robot i's urgency level: 0 = normal,
    // and a robot at a higher level is always put ahead of every robot at a lower
    // one (the simulator uses 1 = needs to charge, 2 = in a charging bay,
    // 3 = charging on an almost empty battery). Level kFrozen (4) means the
    // robot is dead: it must stay where it is and can never be pushed.
    // The result must be collision free:
    //   - each robot stays or moves to a neighbor (Grid::neighbors, 4 or 8-connected),
    //   - no two robots end in the same cell (vertex conflict),
    //   - no two robots swap cells (edge conflict),
    //   - no two diagonal moves cross inside the same 2x2 square (crossing conflict).
    // The simulator checks this independently and stops on a violation.
    virtual Config step(const Config& current, const std::vector<int>& goals,
                        const std::vector<char>& urgent) = 0;
};
