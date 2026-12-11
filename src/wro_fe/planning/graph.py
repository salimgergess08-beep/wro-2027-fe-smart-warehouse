"""Navigation graph generated from config/field.yaml, with A* search and blocking of aisles.

Nodes (field frame, see field.yaml):
  STA, STC          start/park poses on the two charging stations
  L<x>              "lane" at y = poses.read_A.y (free band between corridor and workbench)
  C<k>              corridor point at the mouth of aisle k (y = corridor_y)
  A<k>U<j>          on the travel line of aisle k, level with the j-th unit (0 = workbench end)
  W<i>, P<i>        alignment points in front of workbench place i (Mission 1) / product box i (M2)
Every node is a place where the robot may turn on the spot (>= r_max clearance).
"""
from __future__ import annotations

import heapq
import math

from ..geometry import Pose


class FieldGraph:
    def __init__(self, field: dict, tip: float = 170.0, align_gap: float | None = None):
        self.field = field
        self.nodes: dict[str, Pose] = {}
        self.adj: dict[str, set[str]] = {}
        self.blocked: set[frozenset] = set()
        lane_y = field["poses"]["read_A"][1]
        cy = field["corridor_y"]
        gap = field["wb_align_gap"] if align_gap is None else align_gap
        wb_y = field["workbench"]["y_front"] - gap - tip

        for name, st in field["stations"].items():
            self._add(f"ST{name}", *st["start"][:2])
        lane_x = {round(field["poses"]["read_A"][0]), round(field["poses"]["read_C"][0]),
                  round(field["poses"]["cone_look"][0])}
        lane_x |= {round(a["travel_x"]) for k, a in field["aisles"].items() if k in (2, 3)}
        for i, x in enumerate(field["workbench_place_x"]):
            self._add(f"W{i}", x, wb_y)
            lane_x.add(round(x))
        for i, x in enumerate(field["workbench_product_x"]):
            self._add(f"P{i}", x, wb_y)
            lane_x.add(round(x))
        xs = sorted(lane_x)
        for x in xs:
            self._add(f"L{x}", x, lane_y)
        for a, b in zip(xs, xs[1:]):
            self._edge(f"L{a}", f"L{b}")
        for i, x in enumerate(field["workbench_place_x"]):
            self._edge(f"W{i}", f"L{round(x)}")
        for i, x in enumerate(field["workbench_product_x"]):
            self._edge(f"P{i}", f"L{round(x)}")
        self._edge("STA", f"L{xs[0]}")
        self._edge("STC", f"L{xs[-1]}")

        prev = None
        for k, a in sorted(field["aisles"].items()):
            tx = a["travel_x"]
            self._add(f"C{k}", tx, cy)
            last = f"C{k}"
            for j, uy in enumerate(field["unit_y"]):
                self._add(f"A{k}U{j}", tx, uy)
                self._edge(last, f"A{k}U{j}")
                last = f"A{k}U{j}"
            if prev:
                self._edge(prev, f"C{k}")
            prev = f"C{k}"
            # connect the corridor to the lane at the nearest lane node
            near = min(xs, key=lambda x: abs(x - tx))
            self._edge(f"C{k}", f"L{near}")

    def _add(self, name: str, x: float, y: float) -> None:
        self.nodes[name] = Pose(float(x), float(y))
        self.adj.setdefault(name, set())

    def _edge(self, a: str, b: str) -> None:
        self.adj[a].add(b)
        self.adj[b].add(a)

    def block(self, a: str, b: str) -> None:
        self.blocked.add(frozenset((a, b)))

    def block_aisle(self, k: int) -> None:
        """Close aisle k: its entry edge from the corridor and every edge inside it."""
        self.block(f"C{k}", f"A{k}U0")
        for j in range(len(self.field["unit_y"]) - 1):
            self.block(f"A{k}U{j}", f"A{k}U{j + 1}")

    def unblock_all(self) -> None:
        self.blocked.clear()

    def nearest(self, p: Pose) -> str:
        return min(self.nodes, key=lambda k: self.nodes[k].dist(p))

    def cost(self, a: str, b: str) -> float:
        return self.nodes[a].dist(self.nodes[b]) + 60.0   # + per-node penalty (a turn on the spot)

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
        return sum(self.nodes[a].dist(self.nodes[b]) for a, b in zip(nodes, nodes[1:]))
