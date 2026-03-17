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
)
from std_msgs.msg import String
import json

class OffboardControl(Node):
    def __init__(self):
        super().__init__('offboard_control')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos)
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', qos)
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos)

        self.vehicle_local_position_sub = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.vehicle_local_position_callback, qos)
        self.vehicle_status_sub = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status_v2',
            self.vehicle_status_callback, qos)

        self.command_sub = self.create_subscription(
            String, '/drone/command', self.command_callback, 10)

        # Core state
        self.offboard_setpoint_counter = 0
        self.offboard_engaged = False
        self.command_received = False
        self.vehicle_local_position = VehicleLocalPosition()
        self.vehicle_status = VehicleStatus()

        # Setpoint target (updated by actions)
        self.target_x = 0.0
        self.target_y = 0.0
        self.target_z = 0.0

        # Circle state
        self.circle_active = False
        self.circle_cx = 0.0      # center x
        self.circle_cy = 0.0      # center y
        self.circle_radius = 5.0
        self.circle_altitude = -5.0
        self.circle_speed = 0.3   # radians per second
        self.circle_angle = 0.0   # current angle in radians

        # Square state
        self.square_active = False
        self.square_waypoints = []
        self.square_wp_index = 0
        self.square_threshold = 0.5  # meters, distance to switch waypoint

        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info('Offboard control node started — waiting for commands')

    def vehicle_local_position_callback(self, msg):
        self.vehicle_local_position = msg

    def vehicle_status_callback(self, msg):
        self.vehicle_status = msg

    def command_callback(self, msg):
        try:
            cmd = json.loads(msg.data)
            action = cmd.get('action')
            params = cmd.get('params', {})

            # Stop any active maneuver first
            self.circle_active = False
            self.square_active = False

            if action == 'takeoff':
                altitude = float(params.get('altitude', 5.0))
                self.target_x = 0.0
                self.target_y = 0.0
                self.target_z = -altitude
                self.command_received = True
                self.get_logger().info(f'Takeoff: climbing to {altitude}m')

            elif action == 'land':
                self.publish_vehicle_command(
                    VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.offboard_engaged = False
                self.command_received = False
                self.get_logger().info('Land command sent')

            elif action == 'move_to':
                x = float(params.get('x', 0.0))
                y = float(params.get('y', 0.0))
                z = params.get('z', None)

                if z is None:
                    altitude = abs(self.vehicle_local_position.z)
                else:
                    altitude = abs(float(z))

                # Add current position for relative movement
                self.target_x = self.vehicle_local_position.x + x
                self.target_y = self.vehicle_local_position.y + y
                self.target_z = -altitude
                self.command_received = True
                self.get_logger().info(f'Move to: x={self.target_x} y={self.target_y} z={altitude}m')

            elif action == 'circle':
                radius   = float(params.get('radius', 5.0))
                speed    = float(params.get('speed', 0.3))
                
                altitude = params.get('altitude', None)
                if altitude is None or float(altitude) == 0.0:
                    altitude = abs(self.vehicle_local_position.z)
                else:
                    altitude = abs(float(altitude))
                
                self.circle_cx       = self.vehicle_local_position.x
                self.circle_cy       = self.vehicle_local_position.y
                self.circle_radius   = radius
                self.circle_altitude = -abs(altitude)
                self.circle_speed    = speed
                self.circle_angle    = 0.0
                self.circle_active   = True
                self.command_received = True
                self.get_logger().info(
                    f'Circle: radius={radius}m alt={altitude}m speed={speed}rad/s')

            elif action == 'square':
                side     = float(params.get('side', 5.0))
                
                altitude = params.get('altitude', None)
                if altitude is None or float(altitude) == 0.0:
                    altitude = abs(self.vehicle_local_position.z)
                else:
                    altitude = abs(float(altitude))
                z  = -abs(altitude)
                cx = self.vehicle_local_position.x
                cy = self.vehicle_local_position.y
                h  = side / 2.0
                self.square_waypoints = [
                    ( cx + h,  cy + h, z),
                    ( cx - h,  cy + h, z),
                    ( cx - h,  cy - h, z),
                    ( cx + h,  cy - h, z),
                ]
                self.square_wp_index  = 0
                self.square_active    = True
                self.command_received = True
                self.get_logger().info(f'Square: side={side}m alt={altitude}m')

            else:
                self.get_logger().warn(f'Unknown action: {action}')

        except Exception as e:
            self.get_logger().error(f'Bad command: {e}')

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
        msg.position = [self.target_x, self.target_y, self.target_z]
        msg.yaw       = 0.0
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        self.trajectory_pub.publish(msg)

    def publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.param1          = param1
        msg.param2          = param2
        msg.command         = command
        msg.target_system   = 1
        msg.target_component = 1
        msg.source_system   = 1
        msg.source_component = 1
        msg.from_external   = True
        msg.timestamp       = int(self.get_clock().now().nanoseconds / 1000)
        self.vehicle_command_pub.publish(msg)

    def arm(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info('Arm command sent')

    def engage_offboard_mode(self):
        self.publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.get_logger().info('Offboard mode engaged')

    def update_circle(self):
        # Advance angle by speed * dt (dt = 0.1s at 10Hz)
        self.circle_angle += self.circle_speed * 0.1
        if self.circle_angle > 2 * math.pi:
            self.circle_angle -= 2 * math.pi

        self.target_x = self.circle_cx + self.circle_radius * math.cos(self.circle_angle)
        self.target_y = self.circle_cy + self.circle_radius * math.sin(self.circle_angle)
        self.target_z = self.circle_altitude

    def update_square(self):
        if not self.square_waypoints:
            return

        wp = self.square_waypoints[self.square_wp_index]
        self.target_x = wp[0]
        self.target_y = wp[1]
        self.target_z = wp[2]

        # Check distance to current waypoint
        dx = self.vehicle_local_position.x - wp[0]
        dy = self.vehicle_local_position.y - wp[1]
        dist = math.sqrt(dx*dx + dy*dy)

        if dist < self.square_threshold:
            self.square_wp_index = (self.square_wp_index + 1) % len(self.square_waypoints)
            self.get_logger().info(
                f'Square: reached waypoint, moving to {self.square_wp_index}')

    def timer_callback(self):
        # Update active maneuver setpoint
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