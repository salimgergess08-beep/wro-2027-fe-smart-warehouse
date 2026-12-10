"""Navigation graph (named waypoints from config/field.yaml) with A* and edge blocking (cones)."""
from __future__ import annotations

import heapq
import math

from ..geometry import Pose


class FieldGraph:
    def __init__(self, field: dict):
        self.nodes: dict[str, Pose] = {k: Pose(*v) for k, v in field["nodes"].items()}
        self.adj: dict[str, set[str]] = {k: set() for k in self.nodes}
        for a, b in field["edges"]:
            self.adj[a].add(b)
            self.adj[b].add(a)
        self.blocked: set[frozenset] = set()

    def block(self, a: str, b: str) -> None:
        """Mark an edge as impassable (e.g. a maintenance cone was seen on it)."""
        self.blocked.add(frozenset((a, b)))

    def unblock_all(self) -> None:
        self.blocked.clear()

    def nearest(self, p: Pose) -> str:
        return min(self.nodes, key=lambda k: self.nodes[k].dist(p))

    def cost(self, a: str, b: str) -> float:
        return self.nodes[a].dist(self.nodes[b])

    def path(self, start: str, goal: str) -> list[str] | None:
        """A* shortest path; returns the node list including start and goal, or None."""
        if start == goal:
            return [start]
        h = lambda n: self.nodes[n].dist(self.nodes[goal])  # noqa: E731
        openq = [(h(start), 0.0, start)]
        came: dict[str, str] = {}
        g = {start: 0.0}
        while openq:
            _, gc, n = heapq.heappop(openq)
            if n == goal:
                out = [n]
                while n in came:
                    n = came[n]
                    out.append(n)
                return out[::-1]
            if gc > g.get(n, math.inf):
                continue
            for m in self.adj[n]:
                if frozenset((n, m)) in self.blocked:
                    continue
                ng = gc + self.cost(n, m)
                if ng < g.get(m, math.inf):
                    g[m] = ng
                    came[m] = n
                    heapq.heappush(openq, (ng + h(m), ng, m))
        return None

    def path_length(self, nodes: list[str]) -> float:
        return sum(self.cost(a, b) for a, b in zip(nodes, nodes[1:]))

    def aisle_entry(self, aisle: str, y: float) -> str:
        """Pick the aisle node (south 'S' or north 'N' end) closest in y to a slot."""
        s, n = self.nodes[aisle + "S"], self.nodes[aisle + "N"]
        return aisle + ("S" if abs(s.y - y) <= abs(n.y - y) else "N")
