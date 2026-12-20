import pytest

from drone_perception.swarm_search_planner import (
    assign_priorities,
    generate_grid,
    generate_sweep_path,
    validate_boundary,
)


def square():
    return [(0, 0), (500, 0), (500, 500), (0, 500)]


def test_default_grid_preserves_existing_cell_ids():
    grid, cells = generate_grid(square(), 10)

    assert grid["rows"] == 50
    assert grid["columns"] == 50
    assert grid["total_cells"] == 2500
    assert cells[0]["cell_id"] == "r00c00"
    assert cells[-1]["cell_id"] == "r49c49"


def test_concave_boundary_excludes_cells_outside_polygon():
    polygon = [
        (0, 0), (40, 0), (40, 20),
        (20, 20), (20, 40), (0, 40),
    ]
    grid, cells = generate_grid(polygon, 10)

    assert grid["total_cells"] == 12
    assert all(
        not (cell["center_x"] > 20 and cell["center_y"] > 20)
        for cell in cells
    )


def test_priority_zones_assign_highest_priority():
    _, cells = generate_grid(square(), 10)

    zones = [{
        "boundary": [(0, 0), (100, 0), (100, 100), (0, 100)],
        "priority": 1,
    }]

    assign_priorities(cells, zones, default_priority=4)

    high = next(cell for cell in cells if cell["cell_id"] == "r00c00")
    low = next(cell for cell in cells if cell["cell_id"] == "r20c20")

    assert high["priority"] == 1
    assert low["priority"] == 4


def test_overlapping_zones_use_highest_priority():
    _, cells = generate_grid(square(), 10)

    zones = [
        {
            "boundary": [(0, 0), (100, 0), (100, 100), (0, 100)],
            "priority": 4,
        },
        {
            "boundary": [(0, 0), (50, 0), (50, 50), (0, 50)],
            "priority": 1,
        },
    ]

    assign_priorities(cells, zones)
    cell = next(cell for cell in cells if cell["cell_id"] == "r00c00")
    assert cell["priority"] == 1


def test_sweep_path_visits_every_input_cell_once():
    _, cells = generate_grid(square(), 20)
    path = generate_sweep_path(cells)

    path_ids = [item["cell_id"] for item in path]
    input_ids = [item["cell_id"] for item in cells]

    assert len(path) == len(cells)
    assert len(path_ids) == len(set(path_ids))
    assert set(path_ids) == set(input_ids)


def test_sweep_alternates_direction_between_rows():
    _, cells = generate_grid(
        [(0, 0), (30, 0), (30, 20), (0, 20)],
        10,
    )
    path = generate_sweep_path(cells)

    first_row = [p["cell_id"] for p in path if p["cell_id"].startswith("r00")]
    second_row = [p["cell_id"] for p in path if p["cell_id"].startswith("r01")]

    assert first_row == ["r00c00", "r00c01", "r00c02"]
    assert second_row == ["r01c02", "r01c01", "r01c00"]


def test_rejects_self_intersecting_polygon():
    bow_tie = [(0, 0), (20, 20), (0, 20), (20, 0)]

    with pytest.raises(ValueError, match="self-intersects"):
        validate_boundary(bow_tie)


def test_rejects_invalid_cell_size():
    with pytest.raises(ValueError):
        generate_grid(square(), 0)


def test_rejects_invalid_priority():
    _, cells = generate_grid(square(), 10)

    with pytest.raises(ValueError):
        assign_priorities(cells, default_priority=8)
