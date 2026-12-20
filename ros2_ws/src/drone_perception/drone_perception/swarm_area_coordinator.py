#!/usr/bin/env python3

import json
import os
import tempfile
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from drone_perception.swarm_search_planner import (
    assign_priorities,
    generate_sweep_path,
)


class SwarmAreaCoordinator(Node):

    def __init__(self):
        super().__init__('swarm_area_coordinator')

        self.declare_parameter('area_size_m', 500.0)
        self.declare_parameter('sector_size_m', 250.0)
        self.declare_parameter('cell_size_m', 10.0)
        self.declare_parameter('vehicle_count', 4)
        self.declare_parameter('max_assigned_cells_per_uav', 625)
        self.declare_parameter('default_search_priority', 3)
        self.declare_parameter('priority_zones_json', '[]')
        self.declare_parameter('telemetry_topic', '/swarm/telemetry')
        self.declare_parameter('assignment_topic', '/swarm/assignments')
        self.declare_parameter(
            'coverage_topic', '/swarm/coverage_updates'
        )
        self.declare_parameter(
            'checkpoint_path',
            '~/drone_project_source/MY_AUTONOMOUS_DRONE_SWARM/'
            'ros2_ws/data/swarm_mission_state.json',
        )

        self.area_size = float(
            self.get_parameter('area_size_m').value
        )
        self.sector_size = float(
            self.get_parameter('sector_size_m').value
        )
        self.cell_size = float(
            self.get_parameter('cell_size_m').value
        )
        self.vehicle_count = int(
            self.get_parameter('vehicle_count').value
        )
        self.max_assigned_cells = int(
            self.get_parameter('max_assigned_cells_per_uav').value
        )
        self.default_search_priority = int(
            self.get_parameter('default_search_priority').value
        )
        priority_zones_raw = str(
            self.get_parameter('priority_zones_json').value
        )
        try:
            self.priority_zones = json.loads(priority_zones_raw)
        except json.JSONDecodeError as exc:
            raise ValueError(f'Invalid priority_zones_json: {exc}') from exc
        if not isinstance(self.priority_zones, list):
            raise ValueError('priority_zones_json must contain a JSON list.')
        if not 1 <= self.default_search_priority <= 5:
            raise ValueError('default_search_priority must be from 1 to 5.')
        self.checkpoint_path = Path(
            str(self.get_parameter('checkpoint_path').value)
        ).expanduser()

        telemetry_topic = str(
            self.get_parameter('telemetry_topic').value
        )
        assignment_topic = str(
            self.get_parameter('assignment_topic').value
        )
        coverage_topic = str(
            self.get_parameter('coverage_topic').value
        )

        if self.vehicle_count != 4:
            raise ValueError('This coordinator requires 4 vehicles.')

        if self.max_assigned_cells <= 0:
            raise ValueError('max_assigned_cells_per_uav must be positive.')

        if min(self.area_size, self.sector_size, self.cell_size) <= 0:
            raise ValueError('All dimensions must be positive.')

        if abs(self.area_size - 2.0 * self.sector_size) > 1e-6:
            raise ValueError('Area must be twice the sector size.')

        grid_float = self.area_size / self.cell_size
        if abs(grid_float - round(grid_float)) > 1e-8:
            raise ValueError('Area must be divisible by cell size.')

        sector_cells_float = self.sector_size / self.cell_size
        if abs(sector_cells_float - round(sector_cells_float)) > 1e-8:
            raise ValueError('Sector size must be divisible by cell size.')

        self.grid_size = int(round(grid_float))
        self.cells_per_sector_side = int(round(sector_cells_float))

        self.vehicle_states = {
            i: 'UNKNOWN' for i in range(self.vehicle_count)
        }
        self.seen_online = set()

        self.sectors = {
            'S0': {'primary_uav': 0, 'cell_ids': [], 'reassignment_count': 0},
            'S1': {'primary_uav': 1, 'cell_ids': [], 'reassignment_count': 0},
            'S2': {'primary_uav': 2, 'cell_ids': [], 'reassignment_count': 0},
            'S3': {'primary_uav': 3, 'cell_ids': [], 'reassignment_count': 0},
        }

        # Every cell has one permanent ID and at most one current owner.
        # Visited cells remain visited and are never reassigned.
        self.cells = {}
        self.cell_to_sector = {}

        half = self.cells_per_sector_side

        for row in range(self.grid_size):
            for col in range(self.grid_size):

                if row < half and col < half:
                    sector_id = 'S0'
                elif row < half and col >= half:
                    sector_id = 'S1'
                elif row >= half and col < half:
                    sector_id = 'S2'
                else:
                    sector_id = 'S3'

                cell_id = f'r{row:02d}c{col:02d}'

                self.cells[cell_id] = {
                    'row': row,
                    'col': col,
                    'sector_id': sector_id,
                    'assigned_to': None,
                    'visited': False,
                    'status': 'PENDING',
                    'coverage_fraction': 0.0,
                    'priority': self.default_search_priority,
                    'center_x': (col + 0.5) * self.cell_size,
                    'center_y': (row + 0.5) * self.cell_size,
                }

                self.cell_to_sector[cell_id] = sector_id
                self.sectors[sector_id]['cell_ids'].append(cell_id)

        priority_cells = [
            {
                'cell_id': cell_id,
                'row': cell['row'],
                'col': cell['col'],
                'center_x': cell['center_x'],
                'center_y': cell['center_y'],
                'priority': self.default_search_priority,
            }
            for cell_id, cell in self.cells.items()
        ]
        assign_priorities(
            priority_cells,
            self.priority_zones,
            self.default_search_priority,
        )
        for priority_cell in priority_cells:
            self.cells[priority_cell['cell_id']]['priority'] = (
                priority_cell['priority']
            )

        self.coverage_updates_received = 0
        self.accepted_cell_reports = 0
        self.rejected_cell_reports = 0

        # Restore completed search work. UAV ownership is deliberately
        # not restored; it must be rebuilt from fresh telemetry.
        self.checkpoint_write_enabled = True
        checkpoint_status = self.load_checkpoint()

        if checkpoint_status != 'unsafe':
            self.save_checkpoint()
        else:
            self.get_logger().error(
                'Checkpoint writes disabled because the existing '
                'checkpoint could not be safely quarantined.'
            )

        self.assignment_pub = self.create_publisher(
            String, assignment_topic, 10
        )

        self.telemetry_sub = self.create_subscription(
            String,
            telemetry_topic,
            self.telemetry_callback,
            10,
        )

        self.coverage_sub = self.create_subscription(
            String,
            coverage_topic,
            self.coverage_callback,
            10,
        )

        self.get_logger().info(
            f'Area: {self.area_size:.0f} x {self.area_size:.0f} m.'
        )
        self.get_logger().info(
            f'Grid: {self.grid_size} x {self.grid_size} '
            f'({len(self.cells)} cells).'
        )
        self.get_logger().info(
            f'Cell resolution: {self.cell_size:.1f} m.'
        )
        self.get_logger().info(
            'Four sectors initialized.'
        )
        self.get_logger().info(
            f'Telemetry input: {telemetry_topic}'
        )
        self.get_logger().info(
            f'Coverage input: {coverage_topic}'
        )
        self.get_logger().info(
            f'Assignment output: {assignment_topic}'
        )
        self.get_logger().warning(
            'Planning only. No PX4 flight commands are sent.'
        )

    def load_checkpoint(self):
        """Load and validate persistent mission progress."""
        if not self.checkpoint_path.exists():
            self.get_logger().info(
                f'No mission checkpoint found at {self.checkpoint_path}. '
                'Starting with empty coverage.'
            )
            return 'missing'

        try:
            with self.checkpoint_path.open('r', encoding='utf-8') as stream:
                data = json.load(stream)

            if not isinstance(data, dict):
                raise ValueError('Checkpoint root must be a JSON object.')

            schema = data.get('schema_version')
            if isinstance(schema, bool) or schema not in (1, 2):
                raise ValueError('Unsupported checkpoint schema version.')

            config = data.get('grid_configuration')
            if not isinstance(config, dict):
                raise ValueError('grid_configuration must be an object.')

            expected = {
                'area_size_m': self.area_size,
                'sector_size_m': self.sector_size,
                'cell_size_m': self.cell_size,
                'grid_size': self.grid_size,
                'vehicle_count': self.vehicle_count,
            }

            for key, expected_value in expected.items():
                actual_value = config.get(key)
                if actual_value != expected_value:
                    raise ValueError(
                        f'Checkpoint configuration mismatch for {key}: '
                        f'{actual_value} != {expected_value}'
                    )

            visited_ids = data.get('visited_cell_ids')
            if not isinstance(visited_ids, list):
                raise ValueError('visited_cell_ids must be a list.')

            if any(
                not isinstance(cell_id, str)
                or cell_id not in self.cells
                for cell_id in visited_ids
            ):
                raise ValueError(
                    'Checkpoint contains invalid or unknown cell IDs.'
                )

            if len(visited_ids) != len(set(visited_ids)):
                raise ValueError('Checkpoint contains duplicate cell IDs.')

            sector_counts = data.get('sector_reassignment_counts')
            if not isinstance(sector_counts, dict):
                raise ValueError(
                    'sector_reassignment_counts must be an object.'
                )

            if set(sector_counts) != set(self.sectors):
                raise ValueError(
                    'Checkpoint sector IDs do not match the current mission.'
                )

            validated_counts = {}
            for sector_id in self.sectors:
                count = sector_counts[sector_id]
                if (
                    not isinstance(count, int)
                    or isinstance(count, bool)
                    or count < 0
                ):
                    raise ValueError(
                        f'Invalid reassignment count for {sector_id}.'
                    )
                validated_counts[sector_id] = count

            statistics = data.get('coverage_statistics')
            if not isinstance(statistics, dict):
                raise ValueError('coverage_statistics must be an object.')

            restored_statistics = {}
            for key in (
                'coverage_updates_received',
                'accepted_cell_reports',
                'rejected_cell_reports',
            ):
                value = statistics.get(key)
                if (
                    not isinstance(value, int)
                    or isinstance(value, bool)
                    or value < 0
                ):
                    raise ValueError(
                        f'Invalid or missing checkpoint statistic: {key}.'
                    )
                restored_statistics[key] = value

            # Validate schema-2 progress before applying any restored state.
            restored_progress = {}
            if schema == 2:
                progress_data = data.get('cell_progress')
                if not isinstance(progress_data, dict):
                    raise ValueError('cell_progress must be an object.')
                for cell_id, progress in progress_data.items():
                    if cell_id not in self.cells or not isinstance(progress, dict):
                        raise ValueError('Invalid cell_progress entry.')
                    status = progress.get('status')
                    fraction = progress.get('coverage_fraction')
                    priority = progress.get('priority')
                    if status not in ('PENDING', 'IN_PROGRESS', 'COMPLETE'):
                        raise ValueError(f'Invalid status for {cell_id}.')
                    if (
                        isinstance(fraction, bool)
                        or not isinstance(fraction, (int, float))
                        or not 0.0 <= fraction <= 1.0
                    ):
                        raise ValueError(f'Invalid coverage fraction for {cell_id}.')
                    if (
                        isinstance(priority, bool)
                        or not isinstance(priority, int)
                        or not 1 <= priority <= 5
                    ):
                        raise ValueError(f'Invalid priority for {cell_id}.')
                    if status == 'COMPLETE' and fraction != 1.0:
                        raise ValueError(f'Complete cell {cell_id} must have fraction 1.0.')
                    if status == 'PENDING' and fraction != 0.0:
                        raise ValueError(f'Pending cell {cell_id} must have fraction 0.0.')
                    if status == 'IN_PROGRESS' and not 0.0 < fraction < 1.0:
                        raise ValueError(
                            f'In-progress cell {cell_id} needs '
                            'fraction between 0 and 1.'
                        )
                    restored_progress[cell_id] = (status, float(fraction), priority)

            # A completed cell must agree with the legacy visited list.
            if schema == 2:
                progress_complete = {
                    cell_id for cell_id, value in restored_progress.items()
                    if value[0] == 'COMPLETE'
                }
                if progress_complete != set(visited_ids):
                    raise ValueError('visited_cell_ids and cell_progress disagree.')

            # Apply state only after every field has passed validation.
            for cell_id in visited_ids:
                self.cells[cell_id]['visited'] = True
                self.cells[cell_id]['status'] = 'COMPLETE'
                self.cells[cell_id]['coverage_fraction'] = 1.0
                self.cells[cell_id]['assigned_to'] = None
            for cell_id, (status, fraction, priority) in restored_progress.items():
                cell = self.cells[cell_id]
                cell['status'] = status
                cell['coverage_fraction'] = fraction
                cell['priority'] = priority
                cell['visited'] = status == 'COMPLETE'
                cell['assigned_to'] = None

            for sector_id, count in validated_counts.items():
                self.sectors[sector_id]['reassignment_count'] = count

            self.coverage_updates_received = (
                restored_statistics['coverage_updates_received']
            )
            self.accepted_cell_reports = (
                restored_statistics['accepted_cell_reports']
            )
            self.rejected_cell_reports = (
                restored_statistics['rejected_cell_reports']
            )

            self.get_logger().info(
                f'Restored {len(visited_ids)} visited cells from checkpoint.'
            )
            self.get_logger().info(
                'Restored sector reassignment counts and coverage statistics.'
            )
            self.get_logger().info(
                'Previous UAV ownership was not restored; '
                'fresh telemetry will rebuild assignments.'
            )
            return 'loaded'

        except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
            self.get_logger().error(
                f'Checkpoint rejected: {exc}'
            )

            # Preserve the rejected file for diagnosis/recovery.
            quarantine_path = self.checkpoint_path.with_name(
                f'{self.checkpoint_path.name}.corrupt.{time.time_ns()}'
            )

            try:
                os.replace(self.checkpoint_path, quarantine_path)
                self.get_logger().warning(
                    f'Rejected checkpoint preserved at {quarantine_path}'
                )
                return 'quarantined'

            except OSError as quarantine_error:
                self.checkpoint_write_enabled = False
                self.get_logger().error(
                    'Could not quarantine rejected checkpoint: '
                    f'{quarantine_error}. Checkpoint writes disabled.'
                )
                return 'unsafe'

    def save_checkpoint(self):
        """Atomically save mission progress and sync the containing directory."""
        if not getattr(self, 'checkpoint_write_enabled', True):
            self.get_logger().error(
                'Checkpoint save skipped because checkpoint writes are disabled.'
            )
            return False

        temporary_path = None

        data = {
            'schema_version': 2,
            'saved_at_unix': time.time(),
            'grid_configuration': {
                'area_size_m': self.area_size,
                'sector_size_m': self.sector_size,
                'cell_size_m': self.cell_size,
                'grid_size': self.grid_size,
                'vehicle_count': self.vehicle_count,
            },
            'visited_cell_ids': sorted(
                cell_id
                for cell_id, cell in self.cells.items()
                if cell['status'] == 'COMPLETE'
            ),
            'cell_progress': {
                cell_id: {
                    'status': cell['status'],
                    'coverage_fraction': cell['coverage_fraction'],
                    'priority': cell['priority'],
                }
                for cell_id, cell in self.cells.items()
                if cell['status'] != 'PENDING'
                or cell['priority'] != self.default_search_priority
            },
            'sector_reassignment_counts': {
                sector_id: sector['reassignment_count']
                for sector_id, sector in self.sectors.items()
            },
            'coverage_statistics': {
                'coverage_updates_received': self.coverage_updates_received,
                'accepted_cell_reports': self.accepted_cell_reports,
                'rejected_cell_reports': self.rejected_cell_reports,
            },
        }

        try:
            self.checkpoint_path.parent.mkdir(
                parents=True, exist_ok=True
            )

            with tempfile.NamedTemporaryFile(
                mode='w',
                encoding='utf-8',
                dir=str(self.checkpoint_path.parent),
                prefix=f'.{self.checkpoint_path.name}.',
                suffix='.tmp',
                delete=False,
            ) as stream:
                temporary_path = Path(stream.name)
                json.dump(data, stream, indent=2, sort_keys=True)
                stream.write('\n')
                stream.flush()
                os.fsync(stream.fileno())

            os.replace(temporary_path, self.checkpoint_path)
            temporary_path = None

            # Persist the directory entry update as well as file contents.
            directory_fd = os.open(
                str(self.checkpoint_path.parent),
                os.O_RDONLY | getattr(os, 'O_DIRECTORY', 0),
            )
            try:
                os.fsync(directory_fd)
            finally:
                os.close(directory_fd)

            return True

        except (OSError, TypeError, ValueError) as exc:
            self.get_logger().error(
                f'Failed to save mission checkpoint: {exc}'
            )
            return False

        finally:
            if temporary_path is not None:
                try:
                    temporary_path.unlink(missing_ok=True)
                except OSError:
                    pass

    def online_loads(self):
        """Count unvisited cells currently assigned to ONLINE UAVs."""
        loads = {
            vehicle_id: 0
            for vehicle_id, state in self.vehicle_states.items()
            if state == 'ONLINE'
        }

        for cell in self.cells.values():
            owner = cell['assigned_to']
            if (
                not cell['visited']
                and owner in loads
            ):
                loads[owner] += 1

        return loads

    def select_survivor(self, excluded_uav, loads=None):
        """Select the least-loaded ONLINE UAV with remaining capacity."""
        if loads is None:
            loads = self.online_loads()

        candidates = [
            vehicle_id
            for vehicle_id, load in loads.items()
            if (
                vehicle_id != excluded_uav
                and load < self.max_assigned_cells
            )
        ]

        if not candidates:
            return None

        return min(candidates, key=lambda i: (loads[i], i))

    def telemetry_callback(self, msg):
        try:
            payload = json.loads(msg.data)
            vehicles = payload.get('vehicles', [])
            received_states = {}

            for vehicle in vehicles:
                vehicle_id = int(vehicle['vehicle_id'])

                if vehicle_id not in self.vehicle_states:
                    continue

                state = str(vehicle['state']).upper()

                if state not in ('ONLINE', 'STALE', 'OFFLINE'):
                    state = 'UNKNOWN'

                received_states[vehicle_id] = state

        except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
            self.get_logger().error(f'Invalid telemetry: {exc}')
            return

        # Detect vehicles transitioning from unavailable to ONLINE.
        newly_online = [
            vehicle_id
            for vehicle_id, state in received_states.items()
            if (
                state == 'ONLINE'
                and self.vehicle_states[vehicle_id] != 'ONLINE'
            )
        ]

        self.vehicle_states.update(received_states)

        for vehicle_id, state in self.vehicle_states.items():
            if state == 'ONLINE':
                self.seen_online.add(vehicle_id)

        # Calculate current workload once. Update it as cells are allocated.
        loads = self.online_loads()
        reassigned_sectors = set()
        capacity_blocked = 0

        for cell_id, cell in self.cells.items():
            if cell['visited']:
                continue

            owner = cell['assigned_to']
            sector_id = cell['sector_id']
            primary = self.sectors[sector_id]['primary_uav']

            # Existing ONLINE owner keeps its cells.
            if owner is not None:
                owner_state = self.vehicle_states[owner]

                if owner_state == 'ONLINE':
                    continue

                if owner_state == 'STALE':
                    # Do not reassign during temporary telemetry loss.
                    continue

                # OFFLINE/UNKNOWN owner: release the cell.
                cell['assigned_to'] = None
                reassigned_sectors.add(sector_id)

                # An assigned cell had a previous owner, so it can now
                # be transferred to an available survivor.
                survivor = self.select_survivor(owner, loads)

                if survivor is not None:
                    cell['assigned_to'] = survivor
                    loads[survivor] += 1
                else:
                    capacity_blocked += 1

                continue

            # Cell has no current owner.
            if self.vehicle_states[primary] == 'ONLINE':
                if loads[primary] < self.max_assigned_cells:
                    cell['assigned_to'] = primary
                    loads[primary] += 1
                else:
                    # If the primary is full, another online UAV may help.
                    survivor = self.select_survivor(primary, loads)

                    if survivor is not None:
                        cell['assigned_to'] = survivor
                        loads[survivor] += 1
                        reassigned_sectors.add(sector_id)
                    else:
                        capacity_blocked += 1

                continue

            # Do not steal a sector from a primary that has never connected.
            if primary not in self.seen_online:
                continue

            # Primary was previously active but is now unavailable.
            survivor = self.select_survivor(primary, loads)

            if survivor is not None:
                cell['assigned_to'] = survivor
                loads[survivor] += 1
                reassigned_sectors.add(sector_id)
            else:
                capacity_blocked += 1

        # Recovery-aware balancing:
        # Return unvisited cells in a recovered UAV's primary sector
        # to that UAV. Never move visited cells or cells owned by
        # unavailable/stale UAVs.
        for recovered_uav in newly_online:

            primary_sector = next(
                (
                    sector_id
                    for sector_id, sector in self.sectors.items()
                    if sector['primary_uav'] == recovered_uav
                ),
                None,
            )

            if primary_sector is None:
                continue

            reclaimed = 0

            for cell_id in self.sectors[primary_sector]['cell_ids']:
                cell = self.cells[cell_id]

                if cell['visited']:
                    continue

                old_owner = cell['assigned_to']

                if old_owner is None or old_owner == recovered_uav:
                    continue

                if self.vehicle_states[old_owner] != 'ONLINE':
                    continue

                if loads.get(recovered_uav, 0) >= self.max_assigned_cells:
                    break

                cell['assigned_to'] = recovered_uav
                loads[old_owner] -= 1
                loads[recovered_uav] += 1
                reclaimed += 1

            if reclaimed:
                reassigned_sectors.add(primary_sector)
                self.get_logger().info(
                    f'UAV{recovered_uav} recovered: '
                    f'reclaimed {reclaimed} unvisited cells '
                    f'from {primary_sector}.'
                )

        for sector_id in reassigned_sectors:
            self.sectors[sector_id]['reassignment_count'] += 1
            self.get_logger().warning(
                f'{sector_id}: cells reassigned within UAV capacity limits.'
            )

        if reassigned_sectors:
            self.save_checkpoint()

        if capacity_blocked:
            self.get_logger().warning(
                f'{capacity_blocked} cells remain unassigned: '
                'no ONLINE UAV has available capacity.'
            )

        self.publish_assignments()

    def coverage_callback(self, msg):
        """Accept legacy completion reports or validated partial progress."""
        try:
            payload = json.loads(msg.data)
            vehicle_id = int(payload['vehicle_id'])

            if vehicle_id not in self.vehicle_states:
                raise ValueError('Unknown vehicle ID.')

            if 'cell_updates' in payload:
                updates = payload['cell_updates']
                if not isinstance(updates, list):
                    raise ValueError('cell_updates must be a list.')
                normalized = []
                for update in updates:
                    if not isinstance(update, dict):
                        raise ValueError('Each cell update must be an object.')
                    normalized.append((
                        update.get('cell_id'),
                        update.get('status'),
                        update.get('coverage_fraction'),
                    ))
            else:
                cell_ids = payload.get('cell_ids')
                if not isinstance(cell_ids, list):
                    raise ValueError('cell_ids must be a list.')
                normalized = [
                    (cell_id, 'COMPLETE', 1.0)
                    for cell_id in cell_ids
                ]

        except (ValueError, TypeError, KeyError, json.JSONDecodeError) as exc:
            self.get_logger().error(f'Invalid coverage update: {exc}')
            return

        self.coverage_updates_received += 1
        accepted = 0
        rejected = 0

        for cell_id, status, fraction in normalized:
            if not isinstance(cell_id, str) or cell_id not in self.cells:
                rejected += 1
                continue

            if status not in ('IN_PROGRESS', 'COMPLETE'):
                rejected += 1
                continue

            if (
                isinstance(fraction, bool)
                or not isinstance(fraction, (int, float))
                or not 0.0 < fraction <= 1.0
            ):
                rejected += 1
                continue

            fraction = float(fraction)
            if status == 'COMPLETE' and fraction != 1.0:
                rejected += 1
                continue
            if status == 'IN_PROGRESS' and fraction >= 1.0:
                rejected += 1
                continue

            cell = self.cells[cell_id]

            # Only the current owner may report progress.
            if cell['assigned_to'] != vehicle_id:
                rejected += 1
                continue

            # Completed cells are immutable.
            if cell['status'] == 'COMPLETE':
                rejected += 1
                continue

            # Progress is monotonic; stale reports cannot roll it back.
            if fraction < cell['coverage_fraction']:
                rejected += 1
                continue

            if status == 'COMPLETE':
                cell['status'] = 'COMPLETE'
                cell['coverage_fraction'] = 1.0
                cell['visited'] = True
                cell['assigned_to'] = None
            else:
                cell['status'] = 'IN_PROGRESS'
                cell['coverage_fraction'] = fraction

            accepted += 1

        self.accepted_cell_reports += accepted
        self.rejected_cell_reports += rejected

        self.save_checkpoint()

        if accepted:
            self.get_logger().info(
                f'UAV{vehicle_id}: accepted {accepted} cell progress updates.'
            )
        if rejected:
            self.get_logger().warning(
                f'UAV{vehicle_id}: rejected {rejected} invalid, unowned, '
                'duplicate, or regressive progress reports.'
            )

        self.publish_assignments()

    def get_sector_state(self, sector_id):
        sector = self.sectors[sector_id]
        cells = [
            self.cells[cell_id]
            for cell_id in sector['cell_ids']
        ]

        visited_count = sum(1 for cell in cells if cell['visited'])

        if visited_count == len(cells):
            return 'COMPLETE'

        owners = {
            cell['assigned_to']
            for cell in cells
            if not cell['visited'] and cell['assigned_to'] is not None
        }

        unassigned_count = sum(
            1 for cell in cells
            if not cell['visited'] and cell['assigned_to'] is None
        )

        stale_owner_present = any(
            self.vehicle_states[owner] == 'STALE'
            for owner in owners
        )

        if stale_owner_present:
            return 'TELEMETRY_DEGRADED'

        if unassigned_count:
            loads = self.online_loads()
            has_capacity = any(
                load < self.max_assigned_cells
                for load in loads.values()
            )

            if not has_capacity:
                return 'CAPACITY_EXCEEDED'

            if owners:
                return 'PARTIALLY_ASSIGNED'

        if owners:
            primary = sector['primary_uav']

            if (
                len(owners) > 1
                or any(owner != primary for owner in owners)
                or sector['reassignment_count'] > 0
            ):
                return 'REASSIGNED'

            return 'ASSIGNED'

        primary = sector['primary_uav']

        if primary not in self.seen_online:
            return 'WAITING_FOR_PRIMARY'

        return 'REASSIGNMENT_REQUIRED'

    def publish_assignments(self):
        total_cells = len(self.cells)
        visited_total = sum(
            1 for cell in self.cells.values() if cell['visited']
        )

        sector_output = []

        for sector_id, sector in self.sectors.items():

            grouped_assignments = {
                str(i): []
                for i in range(self.vehicle_count)
            }

            visited_ids = []
            unassigned_ids = []
            assigned_vehicles = set()

            for cell_id in sector['cell_ids']:
                cell = self.cells[cell_id]

                if cell['visited']:
                    visited_ids.append(cell_id)
                elif cell['assigned_to'] is not None:
                    owner = cell['assigned_to']
                    grouped_assignments[str(owner)].append(cell_id)
                    assigned_vehicles.add(owner)
                else:
                    unassigned_ids.append(cell_id)

            visited_count = len(visited_ids)
            in_progress_ids = [
                cell_id for cell_id in sector['cell_ids']
                if self.cells[cell_id]['status'] == 'IN_PROGRESS'
            ]
            sector_total = len(sector['cell_ids'])
            uncovered_count = sector_total - visited_count

            sector_output.append({
                'sector_id': sector_id,
                'primary_uav': sector['primary_uav'],
                'assigned_to': (
                    next(iter(assigned_vehicles))
                    if len(assigned_vehicles) == 1
                    else None
                ),
                'assigned_vehicles': sorted(assigned_vehicles),
                'state': self.get_sector_state(sector_id),
                'bounds_m': self.get_sector_bounds(sector_id),
                'total_cells': sector_total,
                'visited_cells': visited_count,
                'uncovered_cells': uncovered_count,
                'unassigned_cells': len(unassigned_ids),
                'unassigned_cell_ids': unassigned_ids,
                'coverage_pct': (
                    100.0 * visited_count / sector_total
                ),
                'reassignment_count': sector['reassignment_count'],
                'cell_assignments': grouped_assignments,
                'visited_cell_ids': visited_ids,
                'in_progress_cell_ids': in_progress_ids,
                'pending_cells': sum(
                    1 for cell_id in sector['cell_ids']
                    if self.cells[cell_id]['status'] == 'PENDING'
                ),
                'in_progress_cells': len(in_progress_ids),
            })

        vehicle_paths = []
        for vehicle_id in range(self.vehicle_count):
            assigned = [
                {
                    'cell_id': cell_id,
                    'row': cell['row'],
                    'col': cell['col'],
                    'center_x': cell['center_x'],
                    'center_y': cell['center_y'],
                    'priority': cell['priority'],
                    'status': cell['status'],
                    'coverage_fraction': cell['coverage_fraction'],
                }
                for cell_id, cell in self.cells.items()
                if cell['assigned_to'] == vehicle_id
                and cell['status'] != 'COMPLETE'
            ]
            path = []
            for priority in range(1, 6):
                priority_cells = [
                    cell for cell in assigned
                    if cell['priority'] == priority
                ]
                for waypoint in generate_sweep_path(priority_cells):
                    cell = self.cells[waypoint['cell_id']]
                    path.append({
                        **waypoint,
                        'sequence': len(path),
                        'status': cell['status'],
                        'coverage_fraction': cell['coverage_fraction'],
                    })
            vehicle_paths.append({
                'vehicle_id': vehicle_id,
                'waypoint_count': len(path),
                'waypoints': path,
            })

        output = {
            'timestamp_unix': time.time(),
            'mission_frame': {
                'type': 'local_cartesian',
                'x_axis': 'east',
                'y_axis': 'north',
                'origin': 'mission_origin_not_yet_configured',
                'area_size_m': self.area_size,
            },
            'allocation_policy': {
                'max_assigned_cells_per_uav': self.max_assigned_cells,
                'capacity_unit': 'unvisited_cells',
                'only_online_uavs_receive_new_assignments': True,
                'over_capacity_assignments_allowed': False,
            },
            'cell_grid': {
                'rows': self.grid_size,
                'columns': self.grid_size,
                'cell_size_m': self.cell_size,
                'total_cells': total_cells,
                'cell_id_format': 'r<row>c<column>',
            },
            'vehicle_states': [
                {
                    'vehicle_id': vehicle_id,
                    'namespace': f'/uav_{vehicle_id}',
                    'state': state,
                }
                for vehicle_id, state in self.vehicle_states.items()
            ],
            'sectors': sector_output,
            'search_planning': {
                'enabled': True,
                'priority_scale': '1=highest, 5=lowest',
                'default_priority': self.default_search_priority,
                'priority_zones_configured': len(self.priority_zones),
                'path_type': 'priority_ordered_boustrophedon_cell_centres',
                'paths': vehicle_paths,
                'note': (
                    'Geometric cell-centre paths only; obstacle avoidance, '
                    'vehicle dynamics, and flyability validation are not included.'
                ),
            },
            'coverage_tracking': {
                'enabled': True,
                'coverage_update_topic': '/swarm/coverage_updates',
                'updates_received': self.coverage_updates_received,
                'accepted_cell_reports': self.accepted_cell_reports,
                'rejected_cell_reports': self.rejected_cell_reports,
                'visited_cells': visited_total,
                'complete_cells': visited_total,
                'in_progress_cells': sum(
                    1 for cell in self.cells.values()
                    if cell['status'] == 'IN_PROGRESS'
                ),
                'pending_cells': sum(
                    1 for cell in self.cells.values()
                    if cell['status'] == 'PENDING'
                ),
                'uncovered_cells': total_cells - visited_total,
                'unassigned_cells': sum(
                    1 for cell in self.cells.values()
                    if not cell['visited'] and cell['assigned_to'] is None
                ),
                'overall_coverage_pct': (
                    100.0 * visited_total / total_cells
                ),
                'note': (
                    'Coverage changes only when an assigned UAV reports '
                    'valid cell IDs. No automatic sensor-based coverage '
                    'detection is connected yet.'
                ),
            },
            'payload': {
                'vehicle_id': 0,
                'mass_kg': 0.150,
                'role': 'DELIVERY_PAYLOAD',
                'separate_from_search_sector_assignment': True,
            },
            'flight_commands_enabled': False,
        }

        message = String()
        message.data = json.dumps(output)
        self.assignment_pub.publish(message)

    def get_sector_bounds(self, sector_id):
        half = self.sector_size

        bounds = {
            'S0': (0.0, half, 0.0, half),
            'S1': (half, self.area_size, 0.0, half),
            'S2': (0.0, half, half, self.area_size),
            'S3': (half, self.area_size, half, self.area_size),
        }

        x_min, x_max, y_min, y_max = bounds[sector_id]

        return {
            'x_min': x_min,
            'x_max': x_max,
            'y_min': y_min,
            'y_max': y_max,
        }


def main(args=None):
    rclpy.init(args=args)
    node = SwarmAreaCoordinator()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_checkpoint()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
