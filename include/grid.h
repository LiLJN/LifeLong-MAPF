#pragma once
// Grid map, warehouse generator and goal-distance table.
//
// Coordinates are 0-indexed: x = column (0..width-1), y = row (0..height-1).
// A cell id is y * width + x. Movement is 8-connected plus "wait" (set
// `connectivity = 4` and call finalize() again for 4-connected moves).
// A diagonal move is only allowed when both cells it cuts past are free of
// shelves, so robots never clip a shelf corner. Every move takes one step;
// a diagonal move costs more battery (see DistanceTable::cost).

#include <algorithm>
#include <climits>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <queue>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

enum class Cell : char { Free = '.', Shelf = '@', Charger = 'C' };

class Grid {
public:
    int width = 0;
    int height = 0;
    std::vector<Cell> cells;
    int connectivity = 8;       // 4 or 8; read by finalize()

    // Filled by finalize():
    std::vector<int> chargers;  // interleaved by corner: TL, TR, BL, BR, TL, ...
    std::vector<int> pickups;   // free cells next to a shelf = task locations

    int size() const { return width * height; }
    int index(int x, int y) const { return y * width + x; }
    int xOf(int id) const { return id % width; }
    int yOf(int id) const { return id / width; }
    bool inBounds(int x, int y) const { return x >= 0 && y >= 0 && x < width && y < height; }
    bool passable(int id) const { return cells[id] != Cell::Shelf; }
    const std::vector<int>& neighbors(int id) const { return adj_[id]; }
    bool isDiagonal(int a, int b) const { return xOf(a) != xOf(b) && yOf(a) != yOf(b); }

    // True if the move a0->a1 and the move b0->b1 cross each other: both are
    // diagonal moves across the same 2x2 square, in opposite diagonals.
    bool crosses(int a0, int a1, int b0, int b1) const {
        if (!isDiagonal(a0, a1) || !isDiagonal(b0, b1)) return false;
        const int c1 = index(xOf(a1), yOf(a0)), c2 = index(xOf(a0), yOf(a1));
        return (b0 == c1 && b1 == c2) || (b0 == c2 && b1 == c1);
    }

    // Build adjacency, the pickup list and the charger list. Call after editing cells.
    void finalize() {
        adj_.assign(size(), {});
        pickups.clear();
        const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
        const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
        const int dirs = connectivity == 8 ? 8 : 4;
        auto open = [&](int x, int y) { return inBounds(x, y) && passable(index(x, y)); };
        for (int id = 0; id < size(); ++id) {
            if (!passable(id)) continue;
            const int x = xOf(id), y = yOf(id);
            bool nextToShelf = false;  // a shelf directly beside it (4-neighborhood)
            for (int k = 0; k < dirs; ++k) {
                const int nx = x + dx[k], ny = y + dy[k];
                if (!inBounds(nx, ny)) continue;
                if (!passable(index(nx, ny))) {
                    if (k < 4) nextToShelf = true;
                    continue;
                }
                // Diagonal: both cells it cuts past must be open (no corner cutting).
                if (k >= 4 && !(open(nx, y) && open(x, ny))) continue;
                adj_[id].push_back(index(nx, ny));
            }
            if (nextToShelf && cells[id] == Cell::Free) pickups.push_back(id);
        }

        // Group chargers by the corner they are closest to, nearest-to-corner first,
        // then interleave so robot i gets a charger in corner i % 4.
        std::vector<std::vector<int>> byCorner(4);
        for (int id = 0; id < size(); ++id) {
            if (cells[id] != Cell::Charger) continue;
            const int c = (xOf(id) >= width / 2 ? 1 : 0) + (yOf(id) >= height / 2 ? 2 : 0);
            byCorner[c].push_back(id);
        }
        for (int c = 0; c < 4; ++c) {
            const int cx = (c & 1) ? width - 1 : 0, cy = (c & 2) ? height - 1 : 0;
            std::sort(byCorner[c].begin(), byCorner[c].end(), [&](int a, int b) {
                const int da = std::abs(xOf(a) - cx) + std::abs(yOf(a) - cy);
                const int db = std::abs(xOf(b) - cx) + std::abs(yOf(b) - cy);
                return da != db ? da < db : a < b;
            });
        }
        chargers.clear();
        for (size_t slot = 0;; ++slot) {
            bool any = false;
            for (int c = 0; c < 4; ++c)
                if (slot < byCorner[c].size()) { chargers.push_back(byCorner[c][slot]); any = true; }
            if (!any) break;
        }
    }

    void save(const std::string& path) const {
        std::ofstream f(path);
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) f << static_cast<char>(cells[index(x, y)]);
            f << '\n';
        }
    }

private:
    std::vector<std::vector<int>> adj_;
};

// A warehouse: a wide free perimeter, rows of 2-deep shelves separated by
// 1-wide aisles, cross aisles every `blockLen` shelf cells, and a 2x2
// charging bay in each corner.
inline Grid makeWarehouse(int width = 32, int height = 20, int blockLen = 6) {
    if (width < 12 || height < 10) throw std::runtime_error("warehouse too small");
    Grid g;
    g.width = width;
    g.height = height;
    g.cells.assign(width * height, Cell::Free);

    const int marginX = 4, marginY = 3;  // free perimeter around the shelving
    for (int y = marginY; y < height - marginY; ++y) {
        for (int x = marginX; x < width - marginX; ++x) {
            const bool shelfRow = (y - marginY) % 3 < 2;               // 2 shelf rows, 1 aisle
            const bool shelfCol = (x - marginX) % (blockLen + 1) < blockLen;  // cross aisle gaps
            if (shelfRow && shelfCol) g.cells[g.index(x, y)] = Cell::Shelf;
        }
    }
    for (int dy = 0; dy < 2; ++dy) {
        for (int dx = 0; dx < 2; ++dx) {
            g.cells[g.index(dx, dy)] = Cell::Charger;
            g.cells[g.index(width - 1 - dx, dy)] = Cell::Charger;
            g.cells[g.index(dx, height - 1 - dy)] = Cell::Charger;
            g.cells[g.index(width - 1 - dx, height - 1 - dy)] = Cell::Charger;
        }
    }
    g.finalize();
    return g;
}

// Text map: '@' or 'T' = shelf/obstacle, 'C' = charger, anything else = free.
inline Grid loadGrid(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("cannot open map file: " + path);
    std::vector<std::string> lines;
    std::string line;
    while (std::getline(f, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (!line.empty()) lines.push_back(line);
    }
    Grid g;
    g.height = static_cast<int>(lines.size());
    for (const auto& l : lines) g.width = std::max(g.width, static_cast<int>(l.size()));
    g.cells.assign(g.width * g.height, Cell::Free);
    for (int y = 0; y < g.height; ++y) {
        for (int x = 0; x < static_cast<int>(lines[y].size()); ++x) {
            const char c = lines[y][x];
            if (c == '@' || c == 'T') g.cells[g.index(x, y)] = Cell::Shelf;
            else if (c == 'C') g.cells[g.index(x, y)] = Cell::Charger;
        }
    }
    g.finalize();
    return g;
}

// Shortest-path distances to a goal, cached per goal. Two kinds:
//   get(goal, from)  fewest steps (BFS). Used for time estimates and clearances.
//   cost(goal, from) cheapest path when a straight move costs 1 and a diagonal
//                    move costs `diagCost` (Dijkstra). PIBT ranks moves by it,
//                    like compute_goal_cost in AStar3D, and times moveCost it is
//                    the battery the trip uses.
class DistanceTable {
public:
    static constexpr int kInf = INT_MAX / 4;

    explicit DistanceTable(const Grid& grid, double diagCost = 1.5)
        : grid_(grid), diagCost_(diagCost) {}

    int get(int goal, int from) {
        auto it = cache_.find(goal);
        if (it == cache_.end()) it = cache_.emplace(goal, bfs(goal)).first;
        return it->second[from];
    }

    double cost(int goal, int from) { return costTable(goal)[from]; }

    // The whole cost-to-go table for one goal (cell -> cost). The reference
    // stays valid until block() is called.
    const std::vector<double>& costTable(int goal) {
        auto it = costCache_.find(goal);
        if (it == costCache_.end()) it = costCache_.emplace(goal, dijkstra(goal)).first;
        return it->second;
    }

    // Cost of one move a -> b (a neighbor): 1 straight, diagCost diagonal.
    double moveCost(int a, int b) const { return grid_.isDiagonal(a, b) ? diagCost_ : 1.0; }

    // Treat `cell` as an obstacle from now on (a robot broke down there): paths
    // go around it, and it is unreachable as a goal. Clears the caches.
    void block(int cell) {
        if (blocked_.empty()) blocked_.assign(grid_.size(), 0);
        blocked_[cell] = 1;
        cache_.clear();
        costCache_.clear();
    }
    bool blocked(int cell) const { return !blocked_.empty() && blocked_[cell]; }

private:
    std::vector<double> dijkstra(int goal) const {
        std::vector<double> d(grid_.size(), kInf);
        if (blocked(goal)) return d;
        using Item = std::pair<double, int>;
        std::priority_queue<Item, std::vector<Item>, std::greater<Item>> pq;
        d[goal] = 0.0;
        pq.push({0.0, goal});
        while (!pq.empty()) {
            const auto [du, u] = pq.top();
            pq.pop();
            if (du > d[u]) continue;
            for (int v : grid_.neighbors(u)) {
                if (blocked(v)) continue;
                const double dv = du + moveCost(u, v);
                if (dv < d[v]) { d[v] = dv; pq.push({dv, v}); }
            }
        }
        return d;
    }

    std::vector<int> bfs(int goal) const {
        std::vector<int> d(grid_.size(), kInf);
        if (blocked(goal)) return d;
        std::queue<int> q;
        d[goal] = 0;
        q.push(goal);
        while (!q.empty()) {
            const int u = q.front();
            q.pop();
            for (int v : grid_.neighbors(u)) {
                if (blocked(v)) continue;
                if (d[v] > d[u] + 1) { d[v] = d[u] + 1; q.push(v); }
            }
        }
        return d;
    }

    const Grid& grid_;
    double diagCost_;
    std::vector<char> blocked_;  // cell -> obstacle added at run time (empty = none)
    std::unordered_map<int, std::vector<int>> cache_;
    std::unordered_map<int, std::vector<double>> costCache_;
};
