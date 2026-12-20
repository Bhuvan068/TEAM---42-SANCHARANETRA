#!/usr/bin/env python3
"""Pure-Python search-grid, priority, and sweep-path planning utilities."""

import math


def validate_boundary(boundary):
    """Validate a simple polygon represented by (east, north) points."""
    if not isinstance(boundary, (list, tuple)) or len(boundary) < 3:
        raise ValueError("Boundary must contain at least three points.")

    points = []
    for point in boundary:
        if not isinstance(point, (list, tuple)) or len(point) != 2:
            raise ValueError("Each boundary point must be an (x, y) pair.")

        x, y = point
        if (
            isinstance(x, bool) or isinstance(y, bool)
            or not isinstance(x, (int, float))
            or not isinstance(y, (int, float))
            or not math.isfinite(x) or not math.isfinite(y)
        ):
            raise ValueError("Boundary coordinates must be finite numbers.")

        points.append((float(x), float(y)))

    if len(set(points)) != len(points):
        raise ValueError("Boundary contains duplicate vertices.")

    if len(points) > 3 and points[0] == points[-1]:
        raise ValueError("Do not repeat the first vertex at the end.")

    count = len(points)
    for i in range(count):
        a1 = points[i]
        a2 = points[(i + 1) % count]

        for j in range(i + 1, count):
            # Adjacent edges share a vertex by design.
            if j == i or j == (i + 1) % count:
                continue
            if i == 0 and j == count - 1:
                continue

            b1 = points[j]
            b2 = points[(j + 1) % count]

            if _segments_intersect(a1, a2, b1, b2):
                raise ValueError("Boundary polygon self-intersects.")

    if abs(_signed_area(points)) < 1e-9:
        raise ValueError("Boundary polygon has zero area.")

    return points


def _signed_area(points):
    total = 0.0
    for i, (x1, y1) in enumerate(points):
        x2, y2 = points[(i + 1) % len(points)]
        total += x1 * y2 - x2 * y1
    return total / 2.0


def _orientation(a, b, c):
    value = (
        (b[0] - a[0]) * (c[1] - a[1])
        - (b[1] - a[1]) * (c[0] - a[0])
    )
    if abs(value) < 1e-10:
        return 0
    return 1 if value > 0 else -1


def _on_segment(a, b, p):
    return (
        min(a[0], b[0]) - 1e-10 <= p[0] <= max(a[0], b[0]) + 1e-10
        and min(a[1], b[1]) - 1e-10 <= p[1] <= max(a[1], b[1]) + 1e-10
    )


def _segments_intersect(a, b, c, d):
    o1 = _orientation(a, b, c)
    o2 = _orientation(a, b, d)
    o3 = _orientation(c, d, a)
    o4 = _orientation(c, d, b)

    if o1 != o2 and o3 != o4:
        return True

    if o1 == 0 and _on_segment(a, b, c):
        return True
    if o2 == 0 and _on_segment(a, b, d):
        return True
    if o3 == 0 and _on_segment(c, d, a):
        return True
    if o4 == 0 and _on_segment(c, d, b):
        return True

    return False


def point_in_polygon(point, polygon):
    """Return True if a point is inside or on the polygon boundary."""
    x, y = point
    inside = False

    for i, (x1, y1) in enumerate(polygon):
        x2, y2 = polygon[(i + 1) % len(polygon)]

        cross = (
            (x - x1) * (y2 - y1)
            - (y - y1) * (x2 - x1)
        )
        if abs(cross) < 1e-10 and _on_segment((x1, y1), (x2, y2), (x, y)):
            return True

        if (y1 > y) != (y2 > y):
            intersection_x = x1 + (
                (y - y1) * (x2 - x1) / (y2 - y1)
            )
            if x < intersection_x:
                inside = not inside

    return inside


def generate_grid(boundary, cell_size):
    """Generate cells whose centres fall inside a validated polygon."""
    polygon = validate_boundary(boundary)

    if (
        isinstance(cell_size, bool)
        or not isinstance(cell_size, (int, float))
        or not math.isfinite(cell_size)
        or cell_size <= 0
    ):
        raise ValueError("cell_size must be a positive finite number.")

    cell_size = float(cell_size)
    x_min = min(p[0] for p in polygon)
    x_max = max(p[0] for p in polygon)
    y_min = min(p[1] for p in polygon)
    y_max = max(p[1] for p in polygon)

    columns = math.ceil((x_max - x_min) / cell_size - 1e-12)
    rows = math.ceil((y_max - y_min) / cell_size - 1e-12)

    cells = []
    for row in range(rows):
        for col in range(columns):
            center_x = x_min + (col + 0.5) * cell_size
            center_y = y_min + (row + 0.5) * cell_size

            if not point_in_polygon((center_x, center_y), polygon):
                continue

            cells.append({
                "cell_id": f"r{row:02d}c{col:02d}",
                "row": row,
                "col": col,
                "center_x": center_x,
                "center_y": center_y,
                "priority": 3,
                "status": "PENDING",
            })

    if not cells:
        raise ValueError("Boundary produced no grid cells.")

    grid = {
        "frame": "LOCAL_ENU",
        "x_axis": "EAST",
        "y_axis": "NORTH",
        "origin_x": x_min,
        "origin_y": y_min,
        "cell_size_m": cell_size,
        "rows": rows,
        "columns": columns,
        "total_cells": len(cells),
        "boundary": [list(p) for p in polygon],
    }

    return grid, cells


def assign_priorities(cells, priority_zones=None, default_priority=3):
    """Assign priority 1–5; overlapping zones use the highest priority."""
    if (
        isinstance(default_priority, bool)
        or not isinstance(default_priority, int)
        or not 1 <= default_priority <= 5
    ):
        raise ValueError("default_priority must be an integer from 1 to 5.")

    zones = []
    for zone in priority_zones or []:
        if not isinstance(zone, dict):
            raise ValueError("Each priority zone must be an object.")

        priority = zone.get("priority")
        if (
            isinstance(priority, bool)
            or not isinstance(priority, int)
            or not 1 <= priority <= 5
        ):
            raise ValueError("Zone priority must be an integer from 1 to 5.")

        polygon = validate_boundary(zone.get("boundary"))
        zones.append((priority, polygon))

    for cell in cells:
        point = (cell["center_x"], cell["center_y"])
        priorities = [
            priority
            for priority, polygon in zones
            if point_in_polygon(point, polygon)
        ]
        cell["priority"] = min(priorities) if priorities else default_priority

    return cells


def generate_sweep_path(cells):
    """Generate a deterministic alternating-row path through cell centres."""
    if not cells:
        return []

    rows = {}
    seen = set()

    for cell in cells:
        cell_id = cell["cell_id"]
        if cell_id in seen:
            raise ValueError(f"Duplicate cell in path input: {cell_id}")
        seen.add(cell_id)

        row = cell["row"]
        rows.setdefault(row, []).append(cell)

    path = []
    for row_order, row_number in enumerate(sorted(rows)):
        row_cells = sorted(rows[row_number], key=lambda item: item["col"])

        # Alternate by occupied-row order, not absolute grid row number.
        if row_order % 2 == 1:
            row_cells.reverse()

        for cell in row_cells:
            path.append({
                "cell_id": cell["cell_id"],
                "x": cell["center_x"],
                "y": cell["center_y"],
                "priority": cell.get("priority", 3),
            })

    return path
