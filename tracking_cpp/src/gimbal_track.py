#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64

from yolo_msgs.msg import DetectionArray

from px4_msgs.msg import (
    TrajectorySetpoint,
    OffboardControlMode,
    VehicleCommand
)


class GimbalTrackerTakeoff(Node):

    def __init__(self):
        super().__init__('gimbal_tracker_takeoff')

        # ---------------- CONFIG ----------------
        self.image_center_x = 640
        self.target_altitude = -5.0  # PX4 NED (negative = up)

        # ---------------- STATE ----------------
        self.gimbal_yaw = 0.0
        self.armed = False
        self.offboard_set = False
        self.took_off = False

        # ---------------- PUBLISHERS ----------------
        self.gimbal_pub = self.create_publisher(
            Float64,
            '/model/x500_gimbal_0/command/gimbal_yaw',
            10
        )

        self.traj_pub = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            10
        )

        self.mode_pub = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            10
        )

        self.cmd_pub = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command',
            10
        )

        # ---------------- SUBSCRIBER ----------------
        self.create_subscription(
            DetectionArray,
            '/yolo/tracking',
            self.detection_callback,
            10
        )

        # ---------------- TIMERS ----------------
        self.create_timer(0.1, self.offboard_loop)   # 10 Hz
        self.create_timer(1.0, self.arm_and_start)   # once per sec

    # =========================================================
    # OFFBOARD STREAM (REQUIRED)
    # =========================================================
    def offboard_loop(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = True
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = True


        self.mode_pub.publish(msg)

    # =========================================================
    # ARM + OFFBOARD + TAKEOFF
    # =========================================================
    def arm_and_start(self):

        # 1. ARM
        if not self.armed:
            self.send_command(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                param1=1.0
            )
            self.get_logger().info("Arming drone...")
            self.armed = True
            return

        # 2. SET OFFBOARD MODE
        if not self.offboard_set:
            self.send_command(
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                param1=1.0,
                param2=6.0   # OFFBOARD mode in PX4
            )
            self.get_logger().info("Switching to OFFBOARD...")
            self.offboard_set = True
            return

        # 3. TAKEOFF INIT (just mark ready)
        if not self.took_off:
            self.get_logger().info("Takeoff initiated...")
            self.took_off = True

    # =========================================================
    # MAIN CONTROL LOOP (VISION)
    # =========================================================
    def detection_callback(self, msg):

        # Always send a stable altitude setpoint FIRST
        traj = TrajectorySetpoint()
        traj.position = [float('nan'), float('nan'), self.target_altitude]
        traj.velocity = [0.0, 0.0, 0.0]
        traj.yaw = 0.0

        # Publish even if no detection (keeps drone stable)
        self.traj_pub.publish(traj)

        if len(msg.detections) == 0:
            # return
            traj = TrajectorySetpoint()
            traj.position = [float('nan'), float('nan'), self.target_altitude]
            traj.velocity = [0.0, 0.0, 0.0]
            traj.yaw = 0.0

            # rotate in place (if supported)
            # traj.yaw_rate = 0.5

            traj.yawspeed = 0.5   # rotate in place

            self.traj_pub.publish(traj)
            return

        det = msg.detections[0]

        target_x = det.bbox.center.position.x
        error_x = target_x - self.image_center_x

        # ---------------- GIMBAL CONTROL ----------------
        kp_gimbal = 0.002
        self.gimbal_yaw += kp_gimbal * error_x
        self.gimbal_yaw = max(min(self.gimbal_yaw, 1.0), -1.0)

        gimbal_msg = Float64()
        gimbal_msg.data = self.gimbal_yaw
        self.gimbal_pub.publish(gimbal_msg)

        # ---------------- DRONE TRANSLATION ----------------
        vy = 0.0

        if abs(self.gimbal_yaw) > 0.9:
            kp_drone = 0.002
            vy = kp_drone * error_x

        traj.velocity = [0.0, vy, 0.0]
        self.traj_pub.publish(traj)

    # =========================================================
    # HELPER: SEND COMMAND
    # =========================================================
    def send_command(self, command, **params):

        msg = VehicleCommand()
        msg.command = command
        msg.param1 = params.get("param1", 0.0)
        msg.param2 = params.get("param2", 0.0)
        msg.param3 = params.get("param3", 0.0)
        msg.param4 = params.get("param4", 0.0)
        msg.param5 = params.get("param5", 0.0)
        msg.param6 = params.get("param6", 0.0)
        msg.param7 = params.get("param7", 0.0)

        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True

        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GimbalTrackerTakeoff()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()