#!/usr/bin/env python3
"""
R1: Four-UAV disaster-area coverage and failure-reassignment simulator.

Uses a documented 2D grid/kinematic Python simulation.
This is NOT PX4 SITL or ArduPilot SITL.
Only Python standard-library modules are required.
"""

import argparse
import json
import math
from pathlib import Path

COLORS = ["#2563eb", "#16a34a", "#f59e0b", "#a855f7"]
UNCOVERED = "#e5e7eb"


def split_ranges(total, parts):
    return [
        list(range((i * total) // parts, ((i + 1) * total) // parts))
        for i in range(parts)
    ]


def route_for_rows(rows, ncols):
    """Generate a boustrophedon/lawnmower path through grid cells."""
    route = []
    for order, row in enumerate(rows):
        cols = range(ncols) if order % 2 == 0 else range(ncols - 1, -1, -1)
        route.extend((row, col) for col in cols)
    return route


def xy(cell, cell_m):
    row, col = cell
    return ((col + 0.5) * cell_m, (row + 0.5) * cell_m)


def route_length(route, cell_m, start_xy=None):
    if not route:
        return 0.0

    total = 0.0
    previous = start_xy

    for cell in route:
        current = xy(cell, cell_m)
        if previous is not None:
            total += math.dist(previous, current)
        previous = current

    return total


def position_at_distance(route, travelled, cell_m):
    if not route:
        return (0.0, 0.0)

    previous = xy(route[0], cell_m)
    remaining = max(0.0, travelled)

    for cell in route[1:]:
        current = xy(cell, cell_m)
        segment = math.dist(previous, current)

        if remaining <= segment:
            if segment == 0:
                return current

            fraction = remaining / segment
            return (
                previous[0] + fraction * (current[0] - previous[0]),
                previous[1] + fraction * (current[1] - previous[1]),
            )

        remaining -= segment
        previous = current

    return xy(route[-1], cell_m)


def cells_visited_by(route, travelled, cell_m):
    visited = set()

    if not route:
        return visited

    visited.add(route[0])
    remaining = max(0.0, travelled)
    previous = xy(route[0], cell_m)

    for cell in route[1:]:
        current = xy(cell, cell_m)
        segment = math.dist(previous, current)

        if remaining + 1e-9 < segment:
            break

        remaining -= segment
        visited.add(cell)
        previous = current

    return visited


def rect(x, y, color, size):
    return (
        f'<rect x="{x}" y="{y}" width="{size}" height="{size}" '
        f'fill="{color}" stroke="#ffffff" stroke-width="0.35"/>'
    )


def write_svg(output, n, initial_owner, covered, final_owner,
              failed_id, metrics, cell_m):

    cell_px = 6
    grid_px = n * cell_px
    panel_x = [35, 405, 775]
    top = 105

    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" '
        'width="1145" height="490" viewBox="0 0 1145 490">',
        '<rect width="100%" height="100%" fill="white"/>',
        '<style>text{font-family:Arial,sans-serif;fill:#111827}'
        '.title{font-size:22px;font-weight:bold}'
        '.sub{font-size:14px}.small{font-size:11px}</style>',
        '<text x="35" y="35" class="title">'
        'R1 - Four-drone disaster-area coverage and recovery</text>',
        f'<text x="35" y="59" class="sub">'
        f'{n * cell_m:.0f} m x {n * cell_m:.0f} m area | '
        f'{n} x {n} cells | {cell_m:g} m resolution | '
        f'{metrics["speed_mps"]:g} m/s</text>',
    ]

    titles = [
        "1. Initial area split",
        "2. Mid-mission failure",
        "3. Reassigned final coverage",
    ]

    for x, title in zip(panel_x, titles):
        svg.append(
            f'<text x="{x}" y="85" class="sub" '
            f'font-weight="bold">{title}</text>'
        )

    for row in range(n):
        for col in range(n):
            x = col * cell_px
            y = row * cell_px
            owner = initial_owner[row][col]

            svg.append(rect(panel_x[0] + x, top + y,
                            COLORS[owner], cell_px))

            failure_color = (
                COLORS[owner] if (row, col) in covered else UNCOVERED
            )
            svg.append(rect(panel_x[1] + x, top + y,
                            failure_color, cell_px))

            svg.append(rect(panel_x[2] + x, top + y,
                            COLORS[final_owner[row][col]], cell_px))

    failed_rows = [
        row for row in range(n)
        if any(
            initial_owner[row][col] == failed_id
            and (row, col) not in covered
            for col in range(n)
        )
    ]

    if failed_rows:
        middle = (min(failed_rows) + max(failed_rows) + 1) / 2
        x = panel_x[1] + grid_px + 7
        y = top + middle * cell_px
        svg.append(
            f'<path d="M{x} {y-7} l14 14 m0 -14 l-14 14" '
            'stroke="#dc2626" stroke-width="3"/>'
        )

    svg.append(
        f'<text x="{panel_x[1]}" y="{top + grid_px + 22}" '
        'class="small">Grey = cells not covered at failure.</text>'
    )
    svg.append(
        f'<text x="{panel_x[2]}" y="{top + grid_px + 22}" '
        'class="small">Remaining cells reassigned to survivors.</text>'
    )

    for drone, color in enumerate(COLORS):
        x = 35 + drone * 130
        svg.append(
            f'<rect x="{x}" y="440" width="13" height="13" fill="{color}"/>'
        )
        svg.append(
            f'<text x="{x+19}" y="451" class="small">Drone {drone+1}</text>'
        )

    svg.append(
        f'<text x="35" y="478" class="small">'
        f'Coverage at failure: {metrics["coverage_at_failure_pct"]:.1f}%'
        f' | Final coverage: {metrics["final_coverage_pct"]:.1f}%'
        ' | Reassignment: YES</text>'
    )
    svg.append('</svg>')

    Path(output).write_text("\n".join(svg), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--area-m", type=float, default=500)
    parser.add_argument("--cell-m", type=float, default=10)
    parser.add_argument("--speed-mps", type=float, default=5)
    parser.add_argument("--fail-drone", type=int, default=2)
    parser.add_argument("--fail-at", type=float, default=0.40)
    parser.add_argument("--pause-at-failure", action="store_true")
    parser.add_argument("--output-dir", default="r1_results")
    args = parser.parse_args()

    if min(args.area_m, args.cell_m, args.speed_mps) <= 0:
        parser.error("Area, cell size and speed must be positive.")

    if not 0 < args.fail_at < 1:
        parser.error("--fail-at must be between 0 and 1.")

    if abs(args.area_m / args.cell_m -
           round(args.area_m / args.cell_m)) > 1e-8:
        parser.error("Area must be an exact multiple of cell size.")

    n = int(round(args.area_m / args.cell_m))
    failed_id = args.fail_drone - 1

    if n < 4 or failed_id not in range(4):
        parser.error("Use at least 4 grid rows and drone number 1-4.")

    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)

    # Stage 1: split the disaster area into four search regions.
    original_bands = split_ranges(n, 4)
    original_routes = [
        route_for_rows(band, n) for band in original_bands
    ]

    original_lengths = [
        route_length(route, args.cell_m)
        for route in original_routes
    ]

    four_drone_normal_s = max(original_lengths) / args.speed_mps

    # One-drone baseline covers the complete area.
    single_route = route_for_rows(list(range(n)), n)
    single_drone_s = (
        route_length(single_route, args.cell_m) / args.speed_mps
    )

    # Stage 2: inject a mid-mission failure.
    failure_time_s = four_drone_normal_s * args.fail_at

    if args.pause_at_failure:
        print("\n[MISSION START] Four drones begin area coverage.")
        print(
            f"[MISSION RUNNING] Normal completion estimate: "
            f"{four_drone_normal_s / 60:.2f} minutes."
        )
        input(
            f"\nPress ENTER to simulate killing Drone "
            f"{args.fail_drone} and trigger reassignment..."
        )
    else:
        print("[MISSION START] Four drones begin area coverage.")

    covered = set()
    current_positions = {}

    for drone_id, route in enumerate(original_routes):
        travelled = min(
            failure_time_s * args.speed_mps,
            original_lengths[drone_id],
        )

        covered.update(
            cells_visited_by(route, travelled, args.cell_m)
        )

        current_positions[drone_id] = position_at_distance(
            route, travelled, args.cell_m
        )

    total_cells = n * n
    failure_coverage_pct = len(covered) / total_cells * 100

    print(
        f"[FAILURE] Drone {args.fail_drone} has failed at "
        f"{failure_time_s:.1f} simulated seconds."
    )

    # Stage 3: repartition every uncovered cell across survivors.
    survivors = [
        drone for drone in range(4) if drone != failed_id
    ]

    new_bands = split_ranges(n, len(survivors))

    initial_owner = [
        [
            next(i for i, band in enumerate(original_bands) if row in band)
            for _ in range(n)
        ]
        for row in range(n)
    ]

    final_owner = [row[:] for row in initial_owner]
    reassigned_paths = {}
    remaining_times = {}

    for drone_id, band in zip(survivors, new_bands):
        remaining_cells = []

        for order, row in enumerate(band):
            cols = (
                range(n)
                if order % 2 == 0
                else range(n - 1, -1, -1)
            )

            for col in cols:
                cell = (row, col)

                if cell not in covered:
                    remaining_cells.append(cell)
                    final_owner[row][col] = drone_id

        reassigned_paths[drone_id] = remaining_cells

        remaining_distance = route_length(
            remaining_cells,
            args.cell_m,
            start_xy=current_positions[drone_id],
        )

        remaining_times[drone_id] = (
            remaining_distance / args.speed_mps
        )

    recovery_time_s = max(remaining_times.values(), default=0)
    failure_mission_s = failure_time_s + recovery_time_s

    final_covered = set(covered)

    for cells in reassigned_paths.values():
        final_covered.update(cells)

    final_coverage_pct = len(final_covered) / total_cells * 100

    metrics = {
        "simulator": "Python grid/kinematic simulator; not PX4 or ArduPilot SITL",
        "area_m": args.area_m,
        "area_m2": args.area_m ** 2,
        "grid_rows": n,
        "grid_columns": n,
        "cell_size_m": args.cell_m,
        "total_cells": total_cells,
        "speed_mps": args.speed_mps,
        "failed_drone": args.fail_drone,
        "failure_fraction": args.fail_at,
        "coverage_at_failure_pct": failure_coverage_pct,
        "final_coverage_pct": final_coverage_pct,
        "single_drone_time_s": single_drone_s,
        "four_drone_time_no_failure_s": four_drone_normal_s,
        "four_drone_time_with_failure_s": failure_mission_s,
        "recovery_time_after_failure_s": recovery_time_s,
        "speedup_no_failure": single_drone_s / four_drone_normal_s,
        "speedup_with_failure": single_drone_s / failure_mission_s,
        "surviving_drones": [i + 1 for i in survivors],
        "reassignment_completed": len(final_covered) == total_cells,
        "coverage_requirement_met": final_coverage_pct >= 95,
        "assumptions": [
            "Flat 2D area; terrain, wind, obstacles and battery are not modelled.",
            "Each cell represents a 10 m by 10 m coverage swath.",
            "Drones travel at constant ground speed.",
            "Failure is injected at a deterministic mission fraction.",
            "All uncovered cells are repartitioned among the surviving drones.",
            "This validates allocation and reassignment logic, not real flight safety."
        ],
    }

    write_svg(
        output / "r1_coverage_demo.svg",
        n,
        initial_owner,
        covered,
        final_owner,
        failed_id,
        metrics,
        args.cell_m,
    )

    (output / "r1_metrics.json").write_text(
        json.dumps(metrics, indent=2),
        encoding="utf-8",
    )

    print("\n========== R1 RESULTS ==========")
    print(f"Area: {args.area_m:.0f} x {args.area_m:.0f} m")
    print(f"Total coverage cells: {total_cells}")
    print(f"Coverage at failure: {failure_coverage_pct:.2f}%")
    print(f"Final coverage: {final_coverage_pct:.2f}%")
    print(f"1-drone time: {single_drone_s / 60:.2f} minutes")
    print(
        f"4-drone time (no failure): "
        f"{four_drone_normal_s / 60:.2f} minutes"
    )
    print(
        f"4-drone time (one failure): "
        f"{failure_mission_s / 60:.2f} minutes"
    )
    print(
        f"Speed-up without failure: "
        f"{single_drone_s / four_drone_normal_s:.2f}x"
    )
    print(
        f"Speed-up with one failure: "
        f"{single_drone_s / failure_mission_s:.2f}x"
    )
    print(
        "Reassignment:",
        "PASS" if metrics["reassignment_completed"] else "FAIL",
    )
    print(
        "95% coverage requirement:",
        "PASS" if metrics["coverage_requirement_met"] else "FAIL",
    )
    print(f"\nVisualisation: {output}/r1_coverage_demo.svg")
    print(f"Metrics:       {output}/r1_metrics.json")


if __name__ == "__main__":
    main()
