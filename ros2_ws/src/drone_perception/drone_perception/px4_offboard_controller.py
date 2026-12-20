
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from std_msgs.msg import String

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleLocalPosition,
    VehicleStatus,
    VehicleCommand,
    VehicleCommandAck,
)


class PX4OffboardController(Node):

    CMD_DO_SET_MODE = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
    CMD_ARM_DISARM = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
    CMD_NAV_LAND = VehicleCommand.VEHICLE_CMD_NAV_LAND

    NAV_STATE_OFFBOARD = VehicleStatus.NAVIGATION_STATE_OFFBOARD
    ARMING_STATE_ARMED = VehicleStatus.ARMING_STATE_ARMED

    ACK_ACCEPTED = VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED
    ACK_TEMP_REJECTED = (
        VehicleCommandAck.VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED
    )
    ACK_IN_PROGRESS = VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS

    def __init__(self):
        super().__init__('px4_offboard_controller')

        self.declare_parameter('enable_auto_takeoff', False)
        self.enable_auto_takeoff = bool(
            self.get_parameter('enable_auto_takeoff').value
        )

        self.declare_parameter('enable_navigation', False)
        self.enable_navigation = bool(
            self.get_parameter('enable_navigation').value
        )

        self.px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # --------------------------------------------------
        # TELEMETRY
        # --------------------------------------------------

        self.local_position = None
        self.vehicle_status = None

        self.last_position_time = None
        self.last_status_time = None
        self.last_navigation_time = None
        self.last_horizontal_lidar_time = None

        self.position_timeout = 0.5
        self.status_timeout = 1.5
        self.navigation_timeout = 0.5
        self.horizontal_lidar_timeout = 0.5

        self.navigation_decision = "UNKNOWN"
        self.horizontal_lidar_status = "UNKNOWN"

        # Explicit mission landing request.
        self.land_requested = False

        self.hold_target = None
        self.initial_position = None
        self.reset_counters = None

        self.telemetry_loss_reported = False
        self.telemetry_lost_while_armed = False

        # --------------------------------------------------
        # MOVEMENT LIMITS
        # --------------------------------------------------

        self.forward_speed = 0.5
        self.lateral_speed = 0.3
        self.backward_speed = 0.2

        self.max_action_duration = 3.0
        self.max_action_distance = 1.0

        # Pause after reaching a movement limit.
        self.movement_pause_duration = 1.0
        self.movement_pause_until = None

        self.action_started_at = None
        self.action_start_position = None

        self.movement_limit_latched = False
        self.last_control_action = "HOLD"

        # Direction locked for the current movement segment.
        self.active_segment_action = None

        # Last commanded horizontal path direction in PX4 local N/E.
        # Backtracking is allowed only if its opposite direction is
        # covered by the rear LiDAR sector.
        self.last_path_vector = None
        self.backtrack_vector = None

        # --------------------------------------------------
        # FLIGHT STATE MACHINE
        # --------------------------------------------------

        self.state = "WAIT_FOR_TELEMETRY"
        self.state_started_at = time.monotonic()

        self.prestream_duration = 1.5

        # Maximum commanded altitude above the initial local position.
        self.max_altitude = 2.0
        self.altitude_ceiling_z = None
        self.altitude_ceiling_margin = 0.25
        self.altitude_recovery_speed = 0.3

        self.takeoff_height = self.max_altitude
        self.takeoff_timeout = 20.0
        self.heading_timeout = 15.0

        self.takeoff_target_z = None

        self.offboard_acknowledged = False
        self.arm_acknowledged = False

        self.acknowledgement_wait_started = None

        # Landing transaction is deliberately one-shot.
        self.land_command_accepted = False
        self.land_command_failed = False
        self.land_command_accepted_at = None
        self.landing_timeout = 30.0

        # --------------------------------------------------
        # COMMAND ACKNOWLEDGEMENT TRANSACTION
        # --------------------------------------------------

        self.pending_command = None
        self.pending_ack_result = None
        self.pending_command_started = None
        self.pending_attempts = 0

        self.ack_timeout = 2.0
        self.max_command_attempts = 3
        self.command_retry_delay = 1.0
        self.last_command_attempt = 0.0

        # --------------------------------------------------
        # PUBLISHERS
        # --------------------------------------------------

        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            self.px4_qos,
        )

        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            self.px4_qos,
        )

        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            self.px4_qos,
        )

        # --------------------------------------------------
        # SUBSCRIBERS
        # --------------------------------------------------

        self.position_sub = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.position_callback,
            self.px4_qos,
        )

        self.status_sub = self.create_subscription(
            VehicleStatus,
            '/fmu/out/vehicle_status_v4',
            self.status_callback,
            self.px4_qos,
        )

        self.ack_sub = self.create_subscription(
            VehicleCommandAck,
            '/fmu/out/vehicle_command_ack_v1',
            self.ack_callback,
            self.px4_qos,
        )

        self.navigation_sub = self.create_subscription(
            String,
            '/drone/navigation_decision',
            self.navigation_callback,
            10,
        )

        # Independent horizontal LiDAR health validation.
        self.horizontal_lidar_sub = self.create_subscription(
            String,
            '/drone/horizontal_lidar_status',
            self.horizontal_lidar_callback,
            10,
        )

        self.mission_command_sub = self.create_subscription(
            String,
            '/drone/mission_command',
            self.mission_command_callback,
            10,
        )

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info(
            "PX4 Offboard Controller initialized with ACK tracking."
        )
        self.get_logger().info(
            f"Automatic takeoff enabled: {self.enable_auto_takeoff}"
        )
        self.get_logger().info(
            f"Autonomous navigation enabled: {self.enable_navigation}"
        )
        self.get_logger().info(
            "Hover continues until an explicit LAND or MISSION_COMPLETE "
            "command is received."
        )
        self.get_logger().info(
            "Movement limits: forward 0.5 m/s, lateral 0.3 m/s, "
            "maximum 3 seconds or 1 metre per segment."
        )
        self.get_logger().info(
            f"Maximum commanded altitude: {self.max_altitude:.2f} m "
            "above the initial local position."
        )
        self.get_logger().info(
            "Movement pause: 1 second, followed by fresh navigation "
            "and horizontal LiDAR health validation."
        )

    # ==================================================
    # CALLBACKS
    # ==================================================

    def position_callback(self, msg):
        previous_position = self.local_position
        self.local_position = msg
        self.last_position_time = time.monotonic()

        if not msg.xy_valid or not msg.z_valid:
            return

        current_position = (
            float(msg.x),
            float(msg.y),
            float(msg.z),
        )

        current_resets = (
            msg.xy_reset_counter,
            msg.z_reset_counter,
        )

        if self.hold_target is None:
            self.hold_target = current_position
            self.initial_position = current_position
            self.altitude_ceiling_z = (
                current_position[2] - self.max_altitude
            )
            self.reset_counters = current_resets

            self.get_logger().info(
                f"Initial position captured: {current_position}"
            )

        elif current_resets != self.reset_counters:
            # Preserve the remaining altitude allowance across an
            # estimator reset instead of granting another 1.5 metres.
            if (
                previous_position is not None
                and previous_position.z_valid
                and self.altitude_ceiling_z is not None
            ):
                remaining_altitude = max(
                    0.0,
                    float(previous_position.z)
                    - float(self.altitude_ceiling_z),
                )
            else:
                remaining_altitude = self.max_altitude

            self.hold_target = current_position
            self.initial_position = current_position
            self.altitude_ceiling_z = (
                current_position[2] - remaining_altitude
            )

            if self.state == "TAKEOFF":
                self.takeoff_target_z = self.altitude_ceiling_z

            self.reset_counters = current_resets

            self.get_logger().warning(
                "PX4 position reset detected. Hold target re-anchored; "
                f"remaining altitude allowance: "
                f"{remaining_altitude:.2f} m."
            )

    def status_callback(self, msg):
        self.vehicle_status = msg
        self.last_status_time = time.monotonic()

    def navigation_callback(self, msg):
        self.navigation_decision = msg.data.strip().upper()
        self.last_navigation_time = time.monotonic()

    def horizontal_lidar_callback(self, msg):
        self.horizontal_lidar_status = msg.data.strip().upper()
        self.last_horizontal_lidar_time = time.monotonic()

    def mission_command_callback(self, msg):
        command = msg.data.strip().upper()

        if command in ("LAND", "MISSION_COMPLETE"):
            self.land_requested = True
            self.get_logger().warning(
                f"Explicit landing request received: {command}"
            )
        else:
            self.get_logger().warning(
                f"Unknown mission command ignored: {command}"
            )

    def ack_callback(self, msg):
        if self.pending_command is None:
            return

        if msg.command != self.pending_command:
            return

        self.pending_ack_result = msg.result

        if msg.result == self.ACK_ACCEPTED:
            self.get_logger().info(
                f"PX4 ACK ACCEPTED: command={msg.command}"
            )

        elif msg.result == self.ACK_IN_PROGRESS:
            self.get_logger().info(
                f"PX4 ACK IN PROGRESS: command={msg.command}"
            )

        else:
            self.get_logger().warning(
                f"PX4 ACK result={msg.result}, command={msg.command}"
            )

    # ==================================================
    # TELEMETRY VALIDATION
    # ==================================================

    def status_is_fresh(self):
        if self.vehicle_status is None or self.last_status_time is None:
            return False

        return (
            time.monotonic() - self.last_status_time
            <= self.status_timeout
        )

    def horizontal_lidar_is_healthy(self):
        if self.last_horizontal_lidar_time is None:
            return False

        if (
            time.monotonic() - self.last_horizontal_lidar_time
            > self.horizontal_lidar_timeout
        ):
            return False

        return self.horizontal_lidar_status == "HEALTHY"

    def telemetry_is_valid(self):
        if self.local_position is None or self.vehicle_status is None:
            return False

        now = time.monotonic()

        if self.last_position_time is None or self.last_status_time is None:
            return False

        if now - self.last_position_time > self.position_timeout:
            return False

        if now - self.last_status_time > self.status_timeout:
            return False

        msg = self.local_position

        return (
            msg.xy_valid
            and msg.z_valid
            and msg.v_xy_valid
            and msg.v_z_valid
            and math.isfinite(float(msg.x))
            and math.isfinite(float(msg.y))
            and math.isfinite(float(msg.z))
        )

    def is_armed(self):
        return (
            self.vehicle_status is not None
            and self.vehicle_status.arming_state == self.ARMING_STATE_ARMED
        )

    def is_offboard(self):
        return (
            self.vehicle_status is not None
            and self.vehicle_status.nav_state == self.NAV_STATE_OFFBOARD
        )

    # ==================================================
    # SETPOINT PUBLISHING
    # ==================================================

    def publish_position_setpoint(self, timestamp, north, east, down):
        # PX4 uses NED coordinates: a more negative Z means higher altitude.
        # Never command a position above the configured ceiling.
        if self.altitude_ceiling_z is not None:
            down = max(float(down), self.altitude_ceiling_z)

        mode = OffboardControlMode()
        mode.timestamp = timestamp
        mode.position = True
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        mode.thrust_and_torque = False
        mode.direct_actuator = False

        sp = TrajectorySetpoint()
        sp.timestamp = timestamp
        sp.position = [
            float(north),
            float(east),
            float(down),
        ]

        nan = float('nan')
        sp.velocity = [nan, nan, nan]
        sp.acceleration = [nan, nan, nan]
        sp.jerk = [nan, nan, nan]
        sp.yaw = nan
        sp.yawspeed = nan

        self.offboard_mode_pub.publish(mode)
        self.trajectory_pub.publish(sp)

    def publish_hold(self, timestamp):
        if self.hold_target is None:
            return

        self.publish_position_setpoint(
            timestamp,
            self.hold_target[0],
            self.hold_target[1],
            self.hold_target[2],
        )

    def publish_velocity(self, timestamp, north, east):
        mode = OffboardControlMode()
        mode.timestamp = timestamp
        mode.position = False
        mode.velocity = True
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        mode.thrust_and_torque = False
        mode.direct_actuator = False

        sp = TrajectorySetpoint()
        sp.timestamp = timestamp

        nan = float('nan')
        sp.position = [nan, nan, nan]

        vertical_velocity = 0.0

        # Positive NED Z velocity commands movement downward.
        # Start a gentle downward correction before reaching the ceiling.
        if (
            self.altitude_ceiling_z is not None
            and self.local_position is not None
            and float(self.local_position.z)
                <= self.altitude_ceiling_z + self.altitude_ceiling_margin
        ):
            vertical_velocity = self.altitude_recovery_speed

        sp.velocity = [north, east, vertical_velocity]
        sp.acceleration = [nan, nan, nan]
        sp.jerk = [nan, nan, nan]
        sp.yaw = float(self.local_position.heading)
        sp.yawspeed = nan

        self.offboard_mode_pub.publish(mode)
        self.trajectory_pub.publish(sp)

    # ==================================================
    # VEHICLE COMMANDS
    # ==================================================

    def send_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()

        msg.timestamp = self.get_clock().now().nanoseconds // 1000

        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.param3 = 0.0
        msg.param4 = 0.0
        msg.param5 = 0.0
        msg.param6 = 0.0
        msg.param7 = 0.0

        msg.command = command

        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True

        self.vehicle_command_pub.publish(msg)

    def reset_transaction(self):
        self.pending_command = None
        self.pending_ack_result = None
        self.pending_command_started = None
        self.pending_attempts = 0

    def command_transaction(self, command, param1=0.0, param2=0.0):
        now = time.monotonic()

        if self.pending_command is not None:
            if self.pending_command != command:
                return "BUSY"

        if self.pending_command is None:
            self.pending_command = command
            self.pending_ack_result = None
            self.pending_attempts = 0
            self.pending_command_started = None

        if self.pending_ack_result is not None:
            result = self.pending_ack_result

            if result == self.ACK_ACCEPTED:
                self.reset_transaction()
                return "ACCEPTED"

            if result == self.ACK_IN_PROGRESS:
                pass

            elif result == self.ACK_TEMP_REJECTED:
                if now - self.last_command_attempt < self.command_retry_delay:
                    return "WAITING"

                self.pending_ack_result = None

            else:
                self.reset_transaction()
                return "REJECTED"

        if self.pending_command_started is not None:
            if now - self.pending_command_started < self.ack_timeout:
                return "WAITING"

        if self.pending_attempts >= self.max_command_attempts:
            self.reset_transaction()
            return "FAILED"

        self.send_command(command, param1, param2)

        self.pending_attempts += 1
        self.pending_command_started = now
        self.last_command_attempt = now
        self.pending_ack_result = None

        self.get_logger().warning(
            f"Command sent: {command}, "
            f"attempt {self.pending_attempts}/{self.max_command_attempts}"
        )

        return "WAITING"

    # ==================================================
    # STATE MANAGEMENT
    # ==================================================

    def change_state(self, new_state):
        if self.state == new_state:
            return

        self.state = new_state
        self.state_started_at = time.monotonic()

        self.get_logger().warning(
            f"FLIGHT STATE: {new_state}"
        )

    def state_elapsed(self):
        return time.monotonic() - self.state_started_at

    def run_flight_sequence(self, timestamp):
        msg = self.local_position

        if self.state == "WAIT_FOR_TELEMETRY":
            if not self.telemetry_is_valid():
                return

            if self.is_armed():
                self.get_logger().error(
                    "Vehicle is already armed. Automatic sequence blocked."
                )
                self.change_state("ABORTED")
                return

            self.change_state("PRESTREAM")
            return

        if self.state == "PRESTREAM":
            self.publish_hold(timestamp)

            if self.state_elapsed() >= self.prestream_duration:
                self.change_state("REQUEST_OFFBOARD")
            return

        if self.state == "REQUEST_OFFBOARD":
            self.publish_hold(timestamp)

            if self.is_offboard():
                self.offboard_acknowledged = True
                self.change_state("REQUEST_ARM")
                return

            if self.state_elapsed() > 20.0:
                self.get_logger().error(
                    "Offboard activation timed out. Takeoff aborted."
                )
                self.change_state("ABORTED")
                return

            if (
                self.offboard_acknowledged
                and self.acknowledgement_wait_started is not None
                and time.monotonic() - self.acknowledgement_wait_started > 5.0
            ):
                self.offboard_acknowledged = False
                self.acknowledgement_wait_started = None
                self.reset_transaction()

            if not self.offboard_acknowledged:
                result = self.command_transaction(
                    self.CMD_DO_SET_MODE,
                    1.0,
                    6.0,
                )

                if result == "ACCEPTED":
                    self.offboard_acknowledged = True
                    self.acknowledgement_wait_started = time.monotonic()

                elif result in ("REJECTED", "FAILED"):
                    self.get_logger().error(
                        f"Offboard request failed: {result}"
                    )
                    self.change_state("ABORTED")
            return

        if self.state == "REQUEST_ARM":
            self.publish_hold(timestamp)

            if not self.is_offboard():
                self.reset_transaction()
                self.offboard_acknowledged = False
                self.acknowledgement_wait_started = None
                self.change_state("REQUEST_OFFBOARD")
                return

            if self.is_armed():
                self.takeoff_target_z = (
                    float(self.initial_position[2]) - self.takeoff_height
                )
                self.change_state("TAKEOFF")
                return

            if self.state_elapsed() > 20.0:
                self.get_logger().error(
                    "Arming timed out. Takeoff aborted."
                )
                self.change_state("ABORTED")
                return

            if (
                self.arm_acknowledged
                and self.acknowledgement_wait_started is not None
                and time.monotonic() - self.acknowledgement_wait_started > 5.0
            ):
                self.arm_acknowledged = False
                self.acknowledgement_wait_started = None
                self.reset_transaction()

            if not self.arm_acknowledged:
                result = self.command_transaction(
                    self.CMD_ARM_DISARM,
                    1.0,
                )

                if result == "ACCEPTED":
                    self.arm_acknowledged = True
                    self.acknowledgement_wait_started = time.monotonic()

                elif result in ("REJECTED", "FAILED"):
                    self.get_logger().error(
                        f"Arm request failed: {result}"
                    )
                    self.change_state("ABORTED")
            return

        if self.state == "TAKEOFF":
            if not self.is_armed() or not self.is_offboard():
                self.get_logger().error(
                    "Armed or Offboard state lost during takeoff."
                )
                self.change_state("LANDING")
                return

            self.publish_position_setpoint(
                timestamp,
                self.initial_position[0],
                self.initial_position[1],
                self.takeoff_target_z,
            )

            altitude_error = abs(
                float(msg.z) - self.takeoff_target_z
            )

            if altitude_error <= 0.20:
                self.hold_target = (
                    self.initial_position[0],
                    self.initial_position[1],
                    self.takeoff_target_z,
                )
                self.change_state("WAIT_FOR_HEADING")
                return

            if self.state_elapsed() > self.takeoff_timeout:
                self.get_logger().error(
                    "Takeoff timeout. Landing requested."
                )
                self.change_state("LANDING")
            return

        if self.state == "WAIT_FOR_HEADING":
            if not self.is_armed():
                self.change_state("LANDED")
                return

            if not self.is_offboard():
                self.change_state("LANDING")
                return

            self.publish_hold(timestamp)

            if (
                msg.heading_good_for_control
                and math.isfinite(float(msg.heading))
            ):
                self.get_logger().info(
                    "Heading approved. Navigation enabled."
                )
                self.change_state("READY")
                return

            if self.state_elapsed() > self.heading_timeout:
                self.get_logger().error(
                    "Heading quality timeout. Landing requested."
                )
                self.change_state("LANDING")
            return

        if self.state == "LANDING":
            if not self.is_armed():
                self.change_state("LANDED")
                return

            if self.land_command_accepted:
                if (
                    self.land_command_accepted_at is not None
                    and time.monotonic() - self.land_command_accepted_at
                    > self.landing_timeout
                ):
                    self.get_logger().error(
                        "Landing command was accepted, but the vehicle "
                        "has not disarmed within the landing timeout. "
                        "Check PX4 status and failsafe behavior."
                    )
                    self.change_state("LANDING_TIMEOUT")
                return

            if self.is_offboard():
                self.publish_hold(timestamp)

            if self.land_command_failed:
                return

            result = self.command_transaction(self.CMD_NAV_LAND)

            if result == "ACCEPTED":
                self.land_command_accepted = True
                self.land_command_accepted_at = time.monotonic()

                self.get_logger().info(
                    "PX4 accepted NAV_LAND. Waiting for vehicle to disarm."
                )

            elif result in ("REJECTED", "FAILED"):
                self.land_command_failed = True

                self.get_logger().error(
                    f"Landing command {result}. No repeated landing "
                    "commands will be sent. PX4 failsafe behavior "
                    "must protect the vehicle."
                )

                self.change_state("LANDING_COMMAND_FAILED")
            return

        if self.state in (
            "ABORTED",
            "LANDED",
            "LANDING_TIMEOUT",
            "LANDING_COMMAND_FAILED",
        ):
            return

    # ==================================================
    # NAVIGATION
    # ==================================================

    def run_navigation(self, timestamp):
        msg = self.local_position
        now = time.monotonic()

        def capture_hold_target():
            self.hold_target = (
                float(msg.x),
                float(msg.y),
                float(msg.z),
            )

        def interrupt_movement(reason):
            if self.active_segment_action is not None:
                self.get_logger().warning(reason)

            self.active_segment_action = None
            self.action_started_at = None
            self.action_start_position = None
            self.movement_limit_latched = False
            self.backtrack_vector = None
            capture_hold_target()
            self.publish_hold(timestamp)
            self.last_control_action = "HOLD"

        if not self.is_armed():
            self.active_segment_action = None
            self.change_state("LANDED")
            return

        if not self.is_offboard():
            self.get_logger().warning(
                "Offboard mode lost during navigation."
            )
            self.active_segment_action = None
            self.change_state("LANDING")
            return

        if not msg.heading_good_for_control:
            interrupt_movement(
                "Heading estimate invalid. Capturing position and holding."
            )
            return

        navigation_fresh = (
            self.last_navigation_time is not None
            and (
                now - self.last_navigation_time
                <= self.navigation_timeout
            )
        )

        lidar_healthy = self.horizontal_lidar_is_healthy()

        if not navigation_fresh or not lidar_healthy:
            candidate = "HOLD"

            reason = (
                "Navigation decision stale"
                if not navigation_fresh
                else "Horizontal LiDAR unavailable"
            )

            if self.last_control_action != "HOLD":
                self.get_logger().warning(
                    f"NAVIGATION HOLD: {reason}"
                )
        else:
            candidate = self.navigation_decision

        movement_actions = (
            "FORWARD",
            "TURN_LEFT",
            "TURN_RIGHT",
            "BACKWARD",
        )

        # Safety decisions immediately cancel the current segment.
        if candidate not in movement_actions:
            interrupt_movement(
                f"Movement interrupted by safety decision: {candidate}"
            )

            self.movement_pause_until = None
            return

        # Hold during the mandatory pause after a completed segment.
        if self.movement_pause_until is not None:
            if now < self.movement_pause_until:
                capture_hold_target()
                self.publish_hold(timestamp)
                self.last_control_action = "HOLD"
                return

            self.movement_pause_until = None
            self.movement_limit_latched = False
            self.active_segment_action = None

            self.get_logger().info(
                "Movement pause complete. "
                "Selecting a fresh movement direction."
            )

        # Start a new bounded movement segment.
        if self.active_segment_action is None:
            self.active_segment_action = candidate
            self.action_started_at = now
            self.action_start_position = (
                float(msg.x),
                float(msg.y),
            )

            if candidate == "BACKWARD":
                # Do not blindly reverse current heading.
                # Reverse the last commanded path vector only when that
                # direction lies inside the rear LiDAR sector (45 degrees).
                if self.last_path_vector is None:
                    interrupt_movement(
                        "Backtracking rejected: no previous path vector recorded."
                    )
                    return

                heading = float(msg.heading)
                if not math.isfinite(heading):
                    interrupt_movement(
                        "Backtracking rejected: invalid heading."
                    )
                    return

                reverse_north = -self.last_path_vector[0]
                reverse_east = -self.last_path_vector[1]

                rear_north = -math.cos(heading)
                rear_east = -math.sin(heading)

                alignment = (
                    reverse_north * rear_north
                    + reverse_east * rear_east
                )

                if alignment < math.cos(math.radians(45.0)):
                    interrupt_movement(
                        "Backtracking rejected: previous path does not "
                        "align with the rear LiDAR sector."
                    )
                    return

                self.backtrack_vector = (
                    reverse_north,
                    reverse_east,
                )

            else:
                self.backtrack_vector = None

            self.get_logger().info(
                "MOVEMENT SEGMENT STARTED: "
                f"{self.active_segment_action}"
            )

        else:
            active = self.active_segment_action

            # Backward movement is allowed only while navigation
            # continues to confirm that reversing is the safe option.
            if active == "BACKWARD" and candidate != "BACKWARD":
                interrupt_movement(
                    "Backward segment interrupted: rear clearance "
                    "or recovery condition is no longer valid."
                )
                return

            # Forward movement must stop if another direction is required.
            if (
                active == "FORWARD"
                and candidate in ("TURN_LEFT", "TURN_RIGHT", "BACKWARD")
            ):
                interrupt_movement(
                    "Forward segment interrupted: obstacle detected."
                )
                return

            # A confirmed clear-forward decision ends a committed turn.
            if (
                active in ("TURN_LEFT", "TURN_RIGHT")
                and candidate in ("FORWARD", "BACKWARD")
            ):
                interrupt_movement(
                    "Turn segment interrupted: forward path is clear."
                )
                return

            # Ignore temporary opposite-turn decisions.
            if (
                active == "TURN_LEFT"
                and candidate == "TURN_RIGHT"
            ) or (
                active == "TURN_RIGHT"
                and candidate == "TURN_LEFT"
            ):
                self.get_logger().warning(
                    "Opposite turn decision ignored. "
                    f"Maintaining committed direction: {active}"
                )

        action = self.active_segment_action

        if self.action_started_at is None or self.action_start_position is None:
            interrupt_movement(
                "Movement segment timing invalid. Entering HOLD."
            )
            return

        elapsed = now - self.action_started_at

        distance = math.hypot(
            float(msg.x) - self.action_start_position[0],
            float(msg.y) - self.action_start_position[1],
        )

        if (
            elapsed >= self.max_action_duration
            or distance >= self.max_action_distance
        ):
            self.get_logger().warning(
                "Movement segment completed. "
                f"Action={action}, "
                f"Elapsed={elapsed:.2f}s, "
                f"Distance={distance:.2f}m"
            )

            self.active_segment_action = None
            self.action_started_at = None
            self.action_start_position = None
            self.backtrack_vector = None

            self.movement_limit_latched = True
            self.movement_pause_until = (
                now + self.movement_pause_duration
            )

            capture_hold_target()
            self.publish_hold(timestamp)
            self.last_control_action = "HOLD"

            self.get_logger().info(
                "CONTROLLER ACTION: HOLD"
            )
            return

        heading = float(msg.heading)

        if not math.isfinite(heading):
            interrupt_movement(
                "Heading value is not finite. Entering HOLD."
            )
            return

        if action == "FORWARD":
            north = self.forward_speed * math.cos(heading)
            east = self.forward_speed * math.sin(heading)

        elif action == "BACKWARD":
            if self.backtrack_vector is None:
                interrupt_movement(
                    "Backtracking vector unavailable. Entering HOLD."
                )
                return

            north = self.backward_speed * self.backtrack_vector[0]
            east = self.backward_speed * self.backtrack_vector[1]

        elif action == "TURN_LEFT":
            north = self.lateral_speed * math.sin(heading)
            east = -self.lateral_speed * math.cos(heading)

        elif action == "TURN_RIGHT":
            north = -self.lateral_speed * math.sin(heading)
            east = self.lateral_speed * math.cos(heading)

        else:
            interrupt_movement(
                "Unknown movement action. Entering HOLD."
            )
            return

        # Remember the actual commanded path direction.
        # Do not overwrite it during BACKWARD, or the retreat direction
        # would reverse itself on the next control-loop iteration.
        if action != "BACKWARD":
            magnitude = math.hypot(north, east)
            if magnitude > 1e-6:
                self.last_path_vector = (
                    north / magnitude,
                    east / magnitude,
                )

        self.publish_velocity(timestamp, north, east)

        if action != self.last_control_action:
            self.get_logger().info(
                f"CONTROLLER ACTION: {action}"
            )

        self.last_control_action = action

    # ==================================================
    # MAIN CONTROL LOOP
    # ==================================================

    def control_loop(self):
        if self.local_position is None or self.hold_target is None:
            return

        timestamp = self.get_clock().now().nanoseconds // 1000

        if not self.telemetry_is_valid():
            if not self.telemetry_loss_reported:
                self.get_logger().error(
                    "Telemetry invalid or stale. Normal setpoint "
                    "publishing stopped. PX4 Offboard-loss failsafe "
                    "must handle this condition."
                )
                self.telemetry_loss_reported = True

            if self.status_is_fresh() and self.is_armed():
                self.telemetry_lost_while_armed = True

            return

        if self.telemetry_loss_reported:
            self.get_logger().warning("Telemetry recovered.")
            self.telemetry_loss_reported = False

            if self.telemetry_lost_while_armed and self.is_armed():
                self.change_state("LANDING")

            self.telemetry_lost_while_armed = False

        # Process explicit landing requests in both operating modes.
        if self.land_requested:
            self.land_requested = False

            if self.is_armed() and self.state not in (
                "LANDING",
                "LANDED",
                "LANDING_TIMEOUT",
                "LANDING_COMMAND_FAILED",
            ):
                self.change_state("LANDING")

            elif not self.is_armed():
                self.get_logger().warning(
                    "Landing request received while disarmed; ignored."
                )

        # Manual mode: never initiate Offboard, arming or takeoff.
        if not self.enable_auto_takeoff:

            if self.is_armed() and self.state == "LANDING":
                self.run_flight_sequence(timestamp)

            else:
                self.publish_hold(timestamp)

            return

        # Automatic takeoff mode.
        if self.state == "READY":
            if self.enable_navigation:
                self.run_navigation(timestamp)
            else:
                # Stage 1: hold indefinitely until an explicit landing request.
                self.publish_hold(timestamp)

        else:
            self.run_flight_sequence(timestamp)


def main(args=None):
    rclpy.init(args=args)
    node = PX4OffboardController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
