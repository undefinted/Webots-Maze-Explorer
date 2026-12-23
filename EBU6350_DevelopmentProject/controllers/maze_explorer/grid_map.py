"""Sensor-built wall map and unweighted graph search. No simulator access."""
from collections import deque
import math

SIZE = 15
PITCH = .25
DELTAS = [(-1, 0), (0, 1), (1, 0), (0, -1)]
HEADINGS = [math.pi/2, 0., -math.pi/2, math.pi]
SIDES = 'NESW'


def wrap(angle):
    return (angle + math.pi) % (2*math.pi) - math.pi


def centre(cell):
    r, c = cell
    return (c+.5)*PITCH, -(r+.5)*PITCH


def adjacent(cell, direction):
    dr, dc = DELTAS[direction]
    return cell[0]+dr, cell[1]+dc


def inside(cell):
    return 0 <= cell[0] < SIZE and 0 <= cell[1] < SIZE


class GridMap:
    def __init__(self):
        self.edges = [[[-1]*4 for _ in range(SIZE)] for _ in range(SIZE)]
        self.visited = set()
        for i in range(SIZE):
            self.observe((0, i), 0, True)
            self.observe((SIZE-1, i), 2, True)
            self.observe((i, 0), 3, True)
            self.observe((i, SIZE-1), 1, True)

    def observe(self, cell, direction, wall):
        other = adjacent(cell, direction)
        value = int(wall or not inside(other))
        self.edges[cell[0]][cell[1]][direction] = value
        if inside(other):
            self.edges[other[0]][other[1]][(direction+2) % 4] = value

    def wall(self, cell, direction):
        return self.edges[cell[0]][cell[1]][direction]

    def shortest(self, start, target=None, explore=False):
        goal = (SIZE-1, SIZE-1)
        queue = deque([start])
        previous = {start: None}
        found = None
        while queue:
            cell = queue.popleft()
            if (explore and cell not in self.visited and cell != goal) or cell == target:
                found = cell
                break
            for direction in range(4):
                other = adjacent(cell, direction)
                if self.wall(cell, direction) != 0 or not inside(other) or other in previous:
                    continue
                if explore and other == goal:
                    continue
                previous[other] = cell
                queue.append(other)
        if found is None:
            return None
        path = []
        while found != start:
            path.append(found)
            found = previous[found]
        return list(reversed(path))

    def codes(self):
        return [[sum((1 << d) for d, wall in enumerate(self.edges[r][c]) if wall != 0)
                 if (r, c) in self.visited else 15 for c in range(SIZE)] for r in range(SIZE)]

    def wall_plane(self, cell, direction):
        """First known wall along a completely observed cardinal ray."""
        at = cell
        for _ in range(SIZE):
            wall = self.wall(at, direction)
            if wall < 0:
                return None
            if wall:
                r, c = at
                return [-r*PITCH-.01, (c+1)*PITCH-.01,
                        -(r+1)*PITCH+.01, c*PITCH+.01][direction]
            at = adjacent(at, direction)
            if not inside(at):
                return None
        return None
