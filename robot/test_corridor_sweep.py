"""25 deterministic tests of corridor width and the frontier inflation parameter.

Synthetic occupancy grids only; no ROS nodes, sensors or motor commands.
"""
import argparse
import csv
import math
import sys
import unittest
from itertools import product
from types import SimpleNamespace as N

from studio_navigation import frontier_goals

RESOLUTION = 0.05
WIDTH_CELLS = (9, 13, 17, 21, 25)
CLEARANCES_M = (0.10, 0.15, 0.20, 0.25, 0.30)
FRONTIER_X = 45  # first unknown column
LENGTH = 65
CASES = tuple(product(WIDTH_CELLS, CLEARANCES_M))


def make_grid(corridor_rows):
    """Two parallel occupied walls and a free/unknown boundary ahead."""
    height = corridor_rows + 4
    cells = [
        100 if not 2 <= y < 2 + corridor_rows else (0 if x < FRONTIER_X else -1)
        for y in range(height) for x in range(LENGTH)
    ]
    return N(
        header=N(frame_id="map"),
        info=N(width=LENGTH, height=height, resolution=RESOLUTION,
               origin=N(position=N(x=0, y=0), orientation=N(x=0, y=0, z=0, w=1))),
        data=cells,
    )


def solve_case(number, corridor_rows, clearance):
    grid = make_grid(corridor_rows)
    pose = {"x": 12.5 * RESOLUTION,
            "y": (2 + corridor_rows / 2) * RESOLUTION,
            "frame": "map"}
    inflation = math.ceil(clearance * 1.42 / RESOLUTION)
    remaining = max(0, corridor_rows - 2 * inflation)
    expected = 1 if remaining >= 4 else 0
    goals = frontier_goals(grid, pose, clearance=clearance)
    # With one unbroken straight frontier, any accepted goal must be on
    # its known-free side and within the surviving central corridor strip.
    valid = all(
        goal["frame"] == "map"
        and goal["kind"] == "frontier"
        and math.floor(goal["x"] / RESOLUTION) == FRONTIER_X - 1
        and 2 + inflation <= math.floor(goal["y"] / RESOLUTION)
        < 2 + corridor_rows - inflation
        and math.hypot(goal["x"] - pose["x"], goal["y"] - pose["y"]) >= 0.45
        for goal in goals
    )
    return {
        "id": f"C{number:02d}",
        "corridor_cells": corridor_rows,
        "corridor_m": f"{corridor_rows * RESOLUTION:.2f}",
        "clearance_m": f"{clearance:.2f}",
        "inflation_cells": inflation,
        "remaining_cells": remaining,
        "expected_goals": expected,
        "observed_goals": len(goals),
        "goal_x_m": f"{goals[0]['x']:.3f}" if goals else "",
        "goal_y_m": f"{goals[0]['y']:.3f}" if goals else "",
        "result": "PASS" if len(goals) == expected and valid else "FAIL",
    }


class CorridorSweepTests(unittest.TestCase):
    pass


def build_test(number, rows, clearance):
    def test(self):
        result = solve_case(number, rows, clearance)
        self.assertEqual(result["result"], "PASS", result)
    return test


for number, (rows, clearance) in enumerate(CASES, 1):
    setattr(CorridorSweepTests, f"test_C{number:02d}", build_test(number, rows, clearance))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", action="store_true", help="Print actual case data as CSV")
    args = parser.parse_args()
    if args.csv:
        results = [solve_case(i, *case) for i, case in enumerate(CASES, 1)]
        writer = csv.DictWriter(sys.stdout, fieldnames=list(results[0]))
        writer.writeheader()
        writer.writerows(results)
        raise SystemExit(any(row["result"] != "PASS" for row in results))
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(CorridorSweepTests)
    raise SystemExit(not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful())
