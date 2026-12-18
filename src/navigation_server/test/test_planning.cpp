#include "navigation_server/planning/astar.hpp"

#include <cstdio>
#include <cstdlib>

namespace {
void require(bool condition, const char *message)
{
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        std::exit(EXIT_FAILURE);
    }
}

int8_t encode(int value)
{
    return static_cast<int8_t>(static_cast<uint8_t>(value));
}
}  // namespace

int main()
{
    constexpr int width = 100;
    constexpr int height = 100;
    constexpr float resolution = 0.05f;
    costmap::Params params;
    params.robot_radius = 0.5f;
    params.safety_margin = 0.1f;

    std::vector<int8_t> cells(width * height, 0);
    cells[50 + width * 50] = encode(254);
    cells[3 + width * 5] = -1;
    cells[80 + width * 80] = encode(100);
    auto map = costmap::build(cells, width, height, resolution, params);
    require(costmap::decode_cell(encode(254)) == 254, "decode wrapped occupancy byte");
    require(!map.traversable(50, 50), "obstacle is blocked");
    require(!map.traversable(61, 50), "robot clearance is blocked");
    require(map.traversable(63, 50), "outside clearance is traversable");
    require(map.is_unknown(3, 5) && map.traversable(3, 5), "unknown allowed by default");
    require(map.extra_cost(80, 80) > 0.0f, "gray occupancy contributes cost");

    // Plan around a wall through its opening into unknown space.
    cells.assign(width * height, 0);
    for (int y = 0; y < 75; ++y) {
        cells[50 + width * y] = encode(254);
    }
    for (int y = 0; y < height; ++y) {
        for (int x = 70; x < width; ++x) {
            cells[x + width * y] = -1;
        }
    }
    map = costmap::build(cells, width, height, resolution, params);
    astar::Params planning;
    const auto route = astar::plan(map, {10, 10}, {90, 10}, planning);
    require(route.found && !route.path.empty(), "route around wall exists");
    require(route.path.front().x == 10 && route.path.back().x == 90, "route endpoints");
    for (const auto &cell : route.path) {
        require(map.traversable(cell.x, cell.y), "route respects clearance");
    }
    require(!astar::plan(map, {10, 10}, {50, 10}, planning).found, "blocked goal rejected");
    const auto snapped = astar::plan(map, {45, 10}, {10, 10}, planning);
    require(snapped.found && snapped.start_snapped, "blocked start snaps to free space");
    require(!astar::plan(map, {-1, 0}, {10, 10}, planning).found, "outside-map start rejected");

    params.allow_unknown = false;
    map = costmap::build(cells, width, height, resolution, params);
    require(!astar::plan(map, {10, 10}, {90, 10}, planning).found, "unknown goal rejected when disabled");

    cells.assign(width * height, 0);
    map = costmap::build(cells, width, height, resolution, params);
    const auto straight = astar::plan(map, {5, 5}, {5, 60}, planning);
    require(straight.found && straight.path.size() == 56, "straight path length");
    require(straight.waypoint_indices.size() == 2, "straight path has endpoint waypoints");
    const auto stationary = astar::plan(map, {5, 5}, {5, 5}, planning);
    require(stationary.found && stationary.path.size() == 1, "start equals goal");
    std::puts("PASS: costmap encoding, clearance, unknown space, routing, snapping, waypoints");
}
