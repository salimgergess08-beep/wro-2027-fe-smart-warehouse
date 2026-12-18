"""Trip planning for Robot 4 (carries 3 boxes: 2 on the belt + 1 in the claw).

Pure functions (no robot, no field I/O) so they can be tested on any PC.

Loading and unloading order is fixed by the mechanism:
    1st box picked -> belt front, then the belt moves it back to the rear place
    2nd box picked -> belt front
    3rd box picked -> stays in the claw
  Mission 1 (bench, roll-off): front box rolls off first; the belt moves the rear box back,
    the claw lowers its box onto the front, ... -> unload order 2nd, 3rd, 1st (any order is fine:
    every bench place scores the same).
  Mission 2 (racks, claw places): the claw box goes first, then the claw takes the front box,
    then the rear one -> unload order is the REVERSE of the load order (last in, first out).
The planner tries every split of the boxes into trips of <= 3 and every load order, and keeps the
cheapest according to `cost(a, b)` = driving cost between two graph nodes (A* path length + turns).
"""
from __future__ import annotations

import itertools
from typing import Callable, Hashable, Sequence

CAPACITY = 3


def _chain(cost: Callable[[str, str], float], nodes: Sequence[str]) -> float:
    return sum(cost(a, b) for a, b in zip(nodes, nodes[1:]))


def _splits(items: Sequence[Hashable]):
    """All ways to cut `items` into consecutive trips of <= CAPACITY, first trips full."""
    items = list(items)
    if len(items) <= CAPACITY:
        yield [items]
        return
    for first in itertools.combinations(items, CAPACITY):
        rest = [i for i in items if i not in first]
        for tail in _splits(rest):
            yield [list(first)] + tail


def plan_mission1(units: Sequence[int], node_of: Callable[[int], str], start: str, bench: str,
                  cost: Callable[[str, str], float]) -> tuple[list[list[int]], float]:
    """Mission 1: pick `units` from the racks and bring them to the bench.
    Returns (trips, cost); each trip is the pick order."""
    best, best_c = [list(units)], float("inf")
    for split in _splits(units):
        total, trips, pos = 0.0, [], start
        for trip in split:
            tc, to = min(((_chain(cost, [pos] + [node_of(u) for u in p] + [bench]), list(p))
                          for p in itertools.permutations(trip)), key=lambda t: t[0])
            total += tc
            trips.append(to)
            pos = bench
        if total < best_c:
            best, best_c = trips, total
    return best, best_c


def plan_mission2(boxes: dict[int, str], pick_node: Callable[[int], str], start: str,
                  cost: Callable[[str, str], float]) -> tuple[list[list[int]], float]:
    """Mission 2: `boxes` = {bench box index: node of the rack aisle point where it goes}.
    Returns (trips, cost); each trip is the LOAD order (unloading is the reverse)."""
    ids = list(boxes)
    best, best_c = [ids], float("inf")
    for split in _splits(ids):
        total, trips, pos = 0.0, [], start
        for trip in split:
            options = []
            for p in itertools.permutations(trip):
                route = [pos] + [pick_node(i) for i in p] + [boxes[i] for i in reversed(p)]
                options.append((_chain(cost, route), list(p)))
            tc, to = min(options, key=lambda t: t[0])
            total += tc
            trips.append(to)
            pos = boxes[to[0]]          # the last box unloaded is the first one loaded
        if total < best_c:
            best, best_c = trips, total
    return best, best_c
