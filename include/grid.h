#pragma once
// Grid map, warehouse generator and goal-distance table.
//
// Coordinates are 0-indexed: x = column (0..width-1), y = row (0..height-1).
// A cell id is y * width + x. Movement is 4-connected plus "wait".

#include <algorithm>
#include <climits>
#include <cstdlib>
#include <fstream>
#include <queue>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

enum class Cell : char { Free = '.', Shelf = '@', Charger = 'C' };

class Grid {
public:
    int width = 0;
    int height = 0;
    std::vector<Cell> cells;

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

    // Build adjacency, the pickup list and the charger list. Call after editing cells.
    void finalize() {
        adj_.assign(size(), {});
        pickups.clear();
        const int dx[4] = {1, -1, 0, 0};
        const int dy[4] = {0, 0, 1, -1};
        for (int id = 0; id < size(); ++id) {
            if (!passable(id)) continue;
            bool nextToShelf = false;
            for (int k = 0; k < 4; ++k) {
                const int nx = xOf(id) + dx[k], ny = yOf(id) + dy[k];
                if (!inBounds(nx, ny)) continue;
                const int n = index(nx, ny);
                if (passable(n)) adj_[id].push_back(n);
                else nextToShelf = true;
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

// True shortest-path distances to a goal (BFS from the goal), cached per goal.
// This is the "heuristic" PIBT uses to rank moves, like compute_goal_cost in AStar3D.
class DistanceTable {
public:
    static constexpr int kInf = INT_MAX / 4;

    explicit DistanceTable(const Grid& grid) : grid_(grid) {}

    int get(int goal, int from) {
        auto it = cache_.find(goal);
        if (it == cache_.end()) it = cache_.emplace(goal, bfs(goal)).first;
        return it->second[from];
    }

private:
    std::vector<int> bfs(int goal) const {
        std::vector<int> d(grid_.size(), kInf);
        std::queue<int> q;
        d[goal] = 0;
        q.push(goal);
        while (!q.empty()) {
            const int u = q.front();
            q.pop();
            for (int v : grid_.neighbors(u)) {
                if (d[v] > d[u] + 1) { d[v] = d[u] + 1; q.push(v); }
            }
        }
        return d;
    }

    const Grid& grid_;
    std::unordered_map<int, std::vector<int>> cache_;
};
