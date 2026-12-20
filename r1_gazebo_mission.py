#!/usr/bin/env python3

import json
import queue
import subprocess
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

WORLD = "village"
ALTITUDE = 5.0
INTERPOLATION_STEPS = 1
FRAME_DELAY = 0.10
SERVICE_TIMEOUT_MS = 15000

VEHICLES = ["uav_0", "uav_1", "uav_2", "uav_3"]

HOME = {
    "uav_0": (-23.0, -23.0),
    "uav_1": (23.0, -23.0),
    "uav_2": (-23.0, 23.0),
    "uav_3": (23.0, 23.0),
}


class FailureListener(Node):
    def __init__(self, failure_queue):
        super().__init__("r1_gazebo_failure_listener")
        self.failure_queue = failure_queue

        self.subscription = self.create_subscription(
            String,
            "/swarm/failure_command",
            self.failure_callback,
            10,
        )

        self.get_logger().info(
            "Listening for UAV failures on /swarm/failure_command"
        )

    def failure_callback(self, msg):
        try:
            command = json.loads(msg.data)
            vehicle_id = int(command["vehicle_id"])
            action = str(command["action"]).upper()

            if vehicle_id not in range(4):
                raise ValueError("vehicle_id must be 0, 1, 2 or 3")

            if action == "FAIL":
                self.failure_queue.put(vehicle_id)
                self.get_logger().warning(
                    f"Failure command received for UAV{vehicle_id}"
                )
            elif action != "RECOVER":
                raise ValueError("action must be FAIL or RECOVER")

        except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
            self.get_logger().error(f"Invalid failure command: {exc}")


def make_path(sector):
    row_start = (sector // 2) * 25
    col_start = (sector % 2) * 25
    cells = []

    for local_row in range(25):
        row = row_start + local_row
        cols = list(range(col_start, col_start + 25))

        if local_row % 2:
            cols.reverse()

        for col in cols:
            cells.append({
                "id": f"r{row:02d}c{col:02d}",
                "row": row,
                "col": col,
            })

    return cells


def cell_position(cell):
    return (
        cell["col"] + 0.5 - 25.0,
        cell["row"] + 0.5 - 25.0,
    )


def pose_vector_request(positions):
    # IMPORTANT: Include only vehicles supplied in positions.
    # Failed UAVs are therefore excluded from future pose updates.
    parts = []

    for vehicle, (x, y) in positions.items():
        parts.append(
            f'pose {{ name: "{vehicle}" '
            f'position {{ x: {x:.3f} y: {y:.3f} z: {ALTITUDE:.3f} }} '
            f'orientation {{ w: 1 }} }}'
        )

    return " ".join(parts)


def send_batch(positions):
    if not positions:
        return

    request = pose_vector_request(positions)
    last_error = ""

    for attempt in range(5):
        try:
            result = subprocess.run(
                [
                    "gz", "service",
                    "-s", f"/world/{WORLD}/set_pose_vector",
                    "--reqtype", "gz.msgs.Pose_V",
                    "--reptype", "gz.msgs.Boolean",
                    "--timeout", str(SERVICE_TIMEOUT_MS),
                    "--req", request,
                ],
                capture_output=True,
                text=True,
                timeout=SERVICE_TIMEOUT_MS / 1000 + 2,
            )

            if result.returncode == 0 and "data: true" in result.stdout:
                return

            last_error = result.stdout + result.stderr

        except subprocess.TimeoutExpired:
            last_error = "Pose vector service timed out"

        time.sleep(0.2)

    raise RuntimeError(f"Gazebo batch pose update failed: {last_error}")


def interpolate_to(current, targets):
    if not targets:
        return

    starts = {
        vehicle: current[vehicle]
        for vehicle in targets
    }

    for step in range(1, INTERPOLATION_STEPS + 1):
        alpha = step / INTERPOLATION_STEPS
        frame = {}

        for vehicle, (tx, ty) in targets.items():
            sx, sy = starts[vehicle]
            frame[vehicle] = (
                sx + (tx - sx) * alpha,
                sy + (ty - sy) * alpha,
            )

        send_batch(frame)
        current.update(frame)
        time.sleep(FRAME_DELAY)


def main():
    rclpy.init()

    failure_queue = queue.Queue()
    listener = FailureListener(failure_queue)

    spin_thread = threading.Thread(
        target=rclpy.spin,
        args=(listener,),
        daemon=True,
    )
    spin_thread.start()

    queues = {
        f"uav_{i}": make_path(i)
        for i in range(4)
    }

    current = dict(HOME)
    progress = {vehicle: 0 for vehicle in VEHICLES}
    completed = set()
    active = set(VEHICLES)
    failed_vehicles = set()
    reassigned = 0

    print("\n========== R1 FOUR-DRONE SEARCH ==========")
    print("Logical area: 500m x 500m")
    print("Gazebo display: 50m x 50m")
    print("Grid: 50 x 50 = 2500 cells")
    print("Altitude: 5m fixed")
    print("Pose updates: batched Pose_V")
    print("Failure input: /swarm/failure_command")
    print("Initial assignment: 625 cells per UAV")
    print("Automatic failure: DISABLED")
    print("Use a separate terminal to trigger UAV failure.")

    print("\nPositioning drones at home...")
    send_batch(current)

    targets = {
        vehicle: cell_position(queues[vehicle][0])
        for vehicle in VEHICLES
    }
    interpolate_to(current, targets)

    print("\nSEARCH STARTED")
    print("Waiting for manual failure command when required.")

    started = time.monotonic()
    last_report = 0

    def process_failures():
        nonlocal reassigned

        while True:
            try:
                vehicle_id = failure_queue.get_nowait()
            except queue.Empty:
                break

            failed_vehicle = f"uav_{vehicle_id}"

            if failed_vehicle not in active:
                print(f"{failed_vehicle} is already inactive.")
                continue

            print("\n========== GAZEBO FAILURE EVENT ==========")
            print(f"{failed_vehicle} FAILED at {current[failed_vehicle]}")
            print(f"Cells completed by failed UAV: {progress[failed_vehicle]}")

            # Remove it from the active set before any further pose updates.
            active.remove(failed_vehicle)
            failed_vehicles.add(failed_vehicle)

            # Release only its remaining unsearched cells.
            remaining = list(queues[failed_vehicle])
            queues[failed_vehicle].clear()
            reassigned += len(remaining)

            survivors = sorted(active)

            print("Unsearched cells released:", len(remaining))

            if survivors:
                for index, cell in enumerate(remaining):
                    queues[survivors[index % len(survivors)]].append(cell)

                for survivor in survivors:
                    extra = sum(
                        1 for cell in remaining
                        if cell in queues[survivor]
                    )
                    print(f"{survivor} received {extra} extra cells")

            else:
                print("WARNING: No surviving UAVs available.")

            print(
                f"{failed_vehicle} is now frozen at its failure position. "
                "It will receive no further pose updates."
            )
            print("==========================================\n")

    try:
        while active:
            # Process commands before selecting the next movement.
            process_failures()

            if not active:
                break

            targets = {}
            next_cells = {}

            for vehicle in sorted(active):
                if queues[vehicle]:
                    cell = queues[vehicle].pop(0)
                    next_cells[vehicle] = cell
                    targets[vehicle] = cell_position(cell)

            if not targets:
                break

            interpolate_to(current, targets)

            for vehicle, cell in next_cells.items():
                completed.add(cell["id"])
                progress[vehicle] += 1

            # Process a failure received during the movement.
            process_failures()

            if len(completed) - last_report >= 100:
                last_report = len(completed)
                print(
                    f"Coverage: {len(completed)}/2500 "
                    f"({len(completed) / 25:.1f}%)"
                )

            active = {
                vehicle for vehicle in active
                if queues[vehicle]
            }

    except KeyboardInterrupt:
        print("\nMission interrupted by user.")
        raise

    search_finished = time.monotonic()
    search_seconds = search_finished - started

    print("\n========== SEARCH COMPLETE ==========")
    print("Completed cells:", len(completed), "/ 2500")
    print("Coverage:", f"{len(completed) / 25:.2f}%")

    print("\n========== RETURN TO HOME ==========")

    return_targets = {
        vehicle: HOME[vehicle]
        for vehicle in VEHICLES
        if vehicle not in failed_vehicles
    }

    interpolate_to(current, return_targets)

    print("Surviving UAVs returned home.")
    print("Failed UAVs remain at their failure positions.")

    total_seconds = time.monotonic() - started

    result = {
        "scenario": "R1_four_drone_manual_failure_return_home",
        "simulation_type": "kinematic Gazebo pose-vector simulation",
        "logical_area_m": [500, 500],
        "gazebo_display_area_m": [50, 50],
        "grid": [50, 50],
        "cell_size_logical_m": 10,
        "altitude_gazebo_m": ALTITUDE,
        "total_cells": 2500,
        "completed_cells": len(completed),
        "coverage_percent": len(completed) / 25,
        "failed_vehicles": sorted(failed_vehicles),
        "reassigned_cells": reassigned,
        "vehicle_cell_counts": progress,
        "search_wall_seconds": search_seconds,
        "search_plus_return_wall_seconds": total_seconds,
        "return_home": {
            vehicle: vehicle not in failed_vehicles
            for vehicle in VEHICLES
        },
        "all_search_cells_completed": len(completed) == 2500,
    }

    output = Path("r1_results/gazebo_mission_results.json")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2))

    print("\n========== FINAL R1 RESULTS ==========")
    print("Coverage:", f"{len(completed) / 25:.2f}%")
    print("Completed:", len(completed), "/ 2500")
    print("Failed UAVs:", sorted(failed_vehicles))
    print("Reassigned cells:", reassigned)
    print("Vehicle counts:", progress)
    print("Search wall time:", f"{search_seconds:.2f}s")
    print("Search + return:", f"{total_seconds:.2f}s")
    print("Results:", output)

    assert len(completed) == 2500, "Search did not complete all cells."
    assert failed_vehicles, "No failure was injected."

    print("\nPASS: full search, manual failure, reassignment and return home.")

    listener.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
