#!/usr/bin/env python3
import rclpy
import math
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
    VehicleAttitude,
)
from std_msgs.msg import String
import json

def quaternion_to_yaw(q):
    """Extract yaw from PX4 quaternion [w, x, y, z]."""
    w, x, y, z = q[0], q[1], q[2], q[3]
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))

class OffboardControl(Node):
    def __init__(self):
        super().__init__('offboard_control')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publishers
        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos)

        # Subscribers
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.vehicle_local_position_callback, qos)
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v2',
            self.vehicle_status_callback, qos)
        self.create_subscription(
            VehicleAttitude, '/fmu/out/vehicle_attitude',
            self.vehicle_attitude_callback, qos)
        self.create_subscription(
            String, '/drone/command',
            self.command_callback, 10)

        # Vehicle state
        self.local_pos = VehicleLocalPosition()
        self.vehicle_status = VehicleStatus()
        self.current_yaw = 0.0

        # Home position (set on first arm)
        self.home_x = 0.0
        self.home_y = 0.0

        # Offboard state
        self.offboard_setpoint_counter = 0
        self.offboard_engaged = False
        self.command_received = False

        # Current target setpoint
        self.target_x = 0.0
        self.target_y = 0.0
        self.target_z = 0.0  # NED, negative = up

        # Circle state
        self.circle_active = False
        self.circle_cx     = 0.0
        self.circle_cy     = 0.0
        self.circle_radius = 5.0
        self.circle_z      = -5.0
        self.circle_speed  = 0.3   # rad/s
        self.circle_angle  = 0.0

        # Square state
        self.square_active     = False
        self.square_waypoints  = []
        self.square_wp_index   = 0
        self.square_threshold  = 0.5  # meters

        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info('Offboard control node ready — waiting for commands')

    # ── Subscribers ──────────────────────────────────────────────────────────

    def vehicle_local_position_callback(self, msg):
        self.local_pos = msg

    def vehicle_status_callback(self, msg):
        self.vehicle_status = msg

    def vehicle_attitude_callback(self, msg):
        self.current_yaw = quaternion_to_yaw(msg.q)

    # ── Helpers ───────────────────────────────────────────────────────────────

    def current_altitude(self):
        """Current altitude in positive meters."""
        return abs(self.local_pos.z)

    def resolve_altitude(self, params, key='altitude'):
        """
        Return altitude in positive meters.
        None / missing / 0.0 → retain current altitude.
        """
        val = params.get(key, None)
        if val is None or float(val) == 0.0:
            return self.current_altitude()
        return abs(float(val))

    def body_to_world(self, forward, right):
        """
        Rotate a body-frame offset (forward, right) into world-frame (dx, dy)
        using current yaw.
        """
        dx = forward * math.cos(self.current_yaw) - right * math.sin(self.current_yaw)
        dy = forward * math.sin(self.current_yaw) + right * math.cos(self.current_yaw)
        return dx, dy

    def stop_maneuvers(self):
        self.circle_active = False
        self.square_active = False

    # ── Command handler ───────────────────────────────────────────────────────

    def command_callback(self, msg):
        try:
            cmd    = json.loads(msg.data)
            action = cmd.get('action')
            params = cmd.get('params', {})

            self.stop_maneuvers()

            if action == 'takeoff':
                altitude = abs(float(params.get('altitude', 5.0)))
                self.target_x = self.local_pos.x
                self.target_y = self.local_pos.y
                self.target_z = -altitude
                # Record home on first takeoff
                if not self.offboard_engaged:
                    self.home_x = self.local_pos.x
                    self.home_y = self.local_pos.y
                self.command_received = True
                self.get_logger().info(f'Takeoff → {altitude}m')

            elif action == 'land':
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.offboard_engaged  = False
                self.command_received  = False
                self.get_logger().info('Landing')

            elif action == 'return_home':
                # PX4 RTL mode
                self.publish_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH)
                self.offboard_engaged = False
                self.command_received = False
                self.get_logger().info('Return to home (RTL)')

            elif action == 'move_to':
                forward = float(params.get('forward', 0.0))
                right   = float(params.get('right',   0.0))
                up      = float(params.get('up',      0.0))

                dx, dy = self.body_to_world(forward, right)
                self.target_x = self.local_pos.x + dx
                self.target_y = self.local_pos.y + dy

                # Relative altitude: current + up offset
                new_alt = self.current_altitude() + up
                self.target_z = -abs(new_alt) if new_alt > 0 else self.target_z
                self.command_received = True
                self.get_logger().info(
                    f'Move → world({self.target_x:.1f}, {self.target_y:.1f}) '
                    f'alt={abs(self.target_z):.1f}m')

            elif action == 'circle':
                radius  = float(params.get('radius', 5.0))
                speed   = float(params.get('speed',  0.3))
                altitude = self.resolve_altitude(params)

                self.circle_cx     = self.local_pos.x
                self.circle_cy     = self.local_pos.y
                self.circle_radius = radius
                self.circle_z      = -altitude
                self.circle_speed  = speed
                self.circle_angle  = 0.0
                self.circle_active = True
                self.command_received = True
                self.get_logger().info(
                    f'Circle → radius={radius}m alt={altitude:.1f}m speed={speed}rad/s')

            elif action == 'square':
                side     = float(params.get('side', 5.0))
                altitude = self.resolve_altitude(params)
                z  = -altitude
                cx = self.local_pos.x
                cy = self.local_pos.y
                h  = side / 2.0
                self.square_waypoints = [
                    (cx + h, cy + h, z),
                    (cx - h, cy + h, z),
                    (cx - h, cy - h, z),
                    (cx + h, cy - h, z),
                ]
                self.square_wp_index  = 0
                self.square_active    = True
                self.command_received = True
                self.get_logger().info(f'Square → side={side}m alt={altitude:.1f}m')

            else:
                self.get_logger().warn(f'Unknown action: {action}')

        except Exception as e:
            self.get_logger().error(f'Bad command: {e}')

    # ── Publishers ────────────────────────────────────────────────────────────

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.position     = True
        msg.velocity     = False
        msg.acceleration = False
        msg.attitude     = False
        msg.body_rate    = False
        msg.timestamp    = int(self.get_clock().now().nanoseconds / 1000)
        self.offboard_mode_pub.publish(msg)

    def publish_trajectory_setpoint(self):
        msg = TrajectorySetpoint()
        msg.position  = [self.target_x, self.target_y, self.target_z]
        msg.yaw       = 0.0
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_pub.publish(msg)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.param1           = param1
        msg.param2           = param2
        msg.command          = command
        msg.target_system    = 1
        msg.target_component = 1
        msg.source_system    = 1
        msg.source_component = 1
        msg.from_external    = True
        msg.timestamp        = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_pub.publish(msg)

    def arm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info('Armed')

    def engage_offboard_mode(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info('Offboard mode engaged')

    # ── Maneuver updaters ─────────────────────────────────────────────────────

    def update_circle(self):
        self.circle_angle += self.circle_speed * 0.1
        if self.circle_angle > 2 * math.pi:
            self.circle_angle -= 2 * math.pi
        self.target_x = self.circle_cx + self.circle_radius * math.cos(self.circle_angle)
        self.target_y = self.circle_cy + self.circle_radius * math.sin(self.circle_angle)
        self.target_z = self.circle_z

    def update_square(self):
        if not self.square_waypoints:
            return
        wp = self.square_waypoints[self.square_wp_index]
        self.target_x = wp[0]
        self.target_y = wp[1]
        self.target_z = wp[2]

        dx   = self.local_pos.x - wp[0]
        dy   = self.local_pos.y - wp[1]
        dist = math.sqrt(dx*dx + dy*dy)
        if dist < self.square_threshold:
            next_idx = (self.square_wp_index + 1) % len(self.square_waypoints)
            self.get_logger().info(
                f'Square: waypoint {self.square_wp_index} → {next_idx}')
            self.square_wp_index = next_idx

    # ── Main loop ─────────────────────────────────────────────────────────────

    def timer_callback(self):
        if self.circle_active:
            self.update_circle()
        elif self.square_active:
            self.update_square()

        self.publish_offboard_control_mode()
        self.publish_trajectory_setpoint()

        if self.command_received and not self.offboard_engaged:
            if self.offboard_setpoint_counter >= 20:
                self.engage_offboard_mode()
                self.arm()
                self.offboard_engaged = True

        if self.offboard_setpoint_counter < 21:
            self.offboard_setpoint_counter += 1


def main(args=None):
    rclpy.init(args=args)
    node = OffboardControl()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()