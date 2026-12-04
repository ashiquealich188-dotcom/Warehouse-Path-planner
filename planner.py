"""A* path planning for a robot on a warehouse grid."""
import argparse
import heapq
import sys

WALL, START, GOAL = "#", "S", "G"


def parse(text):
    grid = [line.rstrip() for line in text.splitlines() if line.strip()]
    if not grid or len({len(row) for row in grid}) != 1:
        raise ValueError("map must be a non-empty rectangle")
    found = {}
    for r, row in enumerate(grid):
        for c, ch in enumerate(row):
            if ch not in "#.SG":
                raise ValueError(f"unknown symbol {ch!r}")
            if ch in (START, GOAL):
                if ch in found:
                    raise ValueError(f"map has more than one {ch}")
                found[ch] = (r, c)
    if len(found) != 2:
        raise ValueError("map needs one S and one G")
    return grid, found[START], found[GOAL]


def neighbours(grid, cell):
    r, c = cell
    for nr, nc in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
        if 0 <= nr < len(grid) and 0 <= nc < len(grid[0]) and grid[nr][nc] != WALL:
            yield nr, nc


def find_path(grid, start, goal):
    """Return the shortest list of cells from start to goal, or None."""
    def estimate(cell):  # Manhattan distance never overestimates on this grid
        return abs(cell[0] - goal[0]) + abs(cell[1] - goal[1])

    frontier = [(estimate(start), 0, start)]
    came_from, cost = {start: None}, {start: 0}
    while frontier:
        _, travelled, cell = heapq.heappop(frontier)
        if cell == goal:
            path = []
            while cell is not None:
                path.append(cell)
                cell = came_from[cell]
            return path[::-1]
        if travelled > cost[cell]:
            continue
        for nxt in neighbours(grid, cell):
            new_cost = travelled + 1
            if new_cost < cost.get(nxt, float("inf")):
                cost[nxt], came_from[nxt] = new_cost, cell
                heapq.heappush(frontier, (new_cost + estimate(nxt), new_cost, nxt))
    return None


def render(grid, path):
    out = [list(row) for row in grid]
    for r, c in path[1:-1]:
        out[r][c] = "*"
    return "\n".join("".join(row) for row in out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map_file")
    args = parser.parse_args()
    try:
        with open(args.map_file, encoding="utf-8") as handle:
            grid, start, goal = parse(handle.read())
    except (OSError, ValueError) as err:
        sys.exit(f"Error: {err}")
    path = find_path(grid, start, goal)
    if path is None:
        sys.exit("No path found")
    print(render(grid, path))
    print(f"Steps: {len(path) - 1}")


if __name__ == "__main__":
    main()
