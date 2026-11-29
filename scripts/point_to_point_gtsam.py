#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

import gtsam
from gtsam import Pose2


class PointToPointGTSAM(Node):

    def __init__(self):
        super().__init__('point_to_point_gtsam')

        # --------------------------------------------------
        # ROS publisher and subscriber
        # --------------------------------------------------

        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        # --------------------------------------------------
        # Goal position
        # --------------------------------------------------

        self.goal_x = 2.0
        self.goal_y = 2.0

        self.goal_tolerance = 0.15

        # --------------------------------------------------
        # Controller parameters
        # --------------------------------------------------

        self.k_linear = 0.5
        self.k_angular = 2.0

        self.max_linear_speed = 0.25
        self.max_angular_speed = 1.0

        # --------------------------------------------------
        # Current robot pose
        # --------------------------------------------------

        self.current_x = None
        self.current_y = None
        self.current_theta = None

        self.last_pose = None

        # --------------------------------------------------
        # GTSAM setup
        # --------------------------------------------------

        self.graph = gtsam.NonlinearFactorGraph()
        self.initial_estimate = gtsam.Values()

        self.isam = gtsam.ISAM2()

        self.pose_index = 0

        # Noise models
        #
        # Isotropic.Sigma() is used instead of
        # Diagonal.Sigmas() because of the GTSAM
        # installation issue encountered earlier.

        self.prior_noise = gtsam.noiseModel.Isotropic.Sigma(
            3,
            0.01
        )

        self.odom_noise = gtsam.noiseModel.Isotropic.Sigma(
            3,
            0.05
        )

        self.initialized = False

        # --------------------------------------------------
        # Timer
        # --------------------------------------------------

        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )

        self.get_logger().info(
            "GTSAM Point-to-Point Controller Started"
        )

        self.get_logger().info(
            f"Goal: ({self.goal_x:.2f}, {self.goal_y:.2f})"
        )

    # ======================================================
    # Odometry callback
    # ======================================================

    def odom_callback(self, msg):

        # Position
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Quaternion
        q = msg.pose.pose.orientation

        # Convert quaternion → yaw
        siny_cosp = 2.0 * (
            q.w * q.z + q.x * q.y
        )

        cosy_cosp = 1.0 - 2.0 * (
            q.y * q.y + q.z * q.z
        )

        theta = math.atan2(
            siny_cosp,
            cosy_cosp
        )

        self.current_x = x
        self.current_y = y
        self.current_theta = theta

        # --------------------------------------------------
        # Convert odometry pose to GTSAM Pose2
        # --------------------------------------------------

        current_pose = Pose2(
            x,
            y,
            theta
        )

        # --------------------------------------------------
        # Initialize GTSAM graph
        # --------------------------------------------------

        if not self.initialized:

            key = gtsam.symbol(
                'x',
                self.pose_index
            )

            # Prior factor
            self.graph.add(
                gtsam.PriorFactorPose2(
                    key,
                    current_pose,
                    self.prior_noise
                )
            )

            self.initial_estimate.insert(
                key,
                current_pose
            )

            self.isam.update(
                self.graph,
                self.initial_estimate
            )

            self.graph.resize(0)
            self.initial_estimate.clear()

            self.last_pose = current_pose

            self.initialized = True

            return

        # --------------------------------------------------
        # Calculate odometry motion
        # --------------------------------------------------

        relative_pose = (
            self.last_pose.between(current_pose)
        )

        self.pose_index += 1

        previous_key = gtsam.symbol(
            'x',
            self.pose_index - 1
        )

        current_key = gtsam.symbol(
            'x',
            self.pose_index
        )

        # --------------------------------------------------
        # Add odometry constraint to GTSAM
        # --------------------------------------------------

        self.graph.add(
            gtsam.BetweenFactorPose2(
                previous_key,
                current_key,
                relative_pose,
                self.odom_noise
            )
        )

        self.initial_estimate.insert(
            current_key,
            current_pose
        )

        # Update iSAM2
        self.isam.update(
            self.graph,
            self.initial_estimate
        )

        self.graph.resize(0)
        self.initial_estimate.clear()

        self.last_pose = current_pose

    # ======================================================
    # Control loop
    # ======================================================

    def control_loop(self):

        if not self.initialized:
            return

        if self.current_x is None:
            return

        # --------------------------------------------------
        # Distance to goal
        # --------------------------------------------------

        dx = self.goal_x - self.current_x
        dy = self.goal_y - self.current_y

        distance = math.sqrt(
            dx * dx + dy * dy
        )

        # --------------------------------------------------
        # Desired heading
        # --------------------------------------------------

        desired_theta = math.atan2(
            dy,
            dx
        )

        # --------------------------------------------------
        # Heading error
        # --------------------------------------------------

        angle_error = (
            desired_theta -
            self.current_theta
        )

        # Normalize angle to [-pi, pi]
        angle_error = math.atan2(
            math.sin(angle_error),
            math.cos(angle_error)
        )

        # --------------------------------------------------
        # Check whether goal is reached
        # --------------------------------------------------

        if distance < self.goal_tolerance:

            cmd = Twist()

            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

            self.cmd_pub.publish(cmd)

            self.get_logger().info(
                "============================"
            )

            self.get_logger().info(
                "GOAL REACHED!"
            )

            self.get_logger().info(
                f"Final position: "
                f"({self.current_x:.2f}, "
                f"{self.current_y:.2f})"
            )

            self.get_logger().info(
                "============================"
            )

            self.timer.cancel()

            return

        # --------------------------------------------------
        # Calculate velocities
        # --------------------------------------------------

        linear_velocity = (
            self.k_linear * distance
        )

        angular_velocity = (
            self.k_angular * angle_error
        )

        # --------------------------------------------------
        # Limit velocities
        # --------------------------------------------------

        linear_velocity = max(
            -self.max_linear_speed,
            min(
                linear_velocity,
                self.max_linear_speed
            )
        )

        angular_velocity = max(
            -self.max_angular_speed,
            min(
                angular_velocity,
                self.max_angular_speed
            )
        )

        # --------------------------------------------------
        # Rotate first if heading error is large
        # --------------------------------------------------

        if abs(angle_error) > math.radians(30):

            linear_velocity = 0.0

        # --------------------------------------------------
        # Create velocity command
        # --------------------------------------------------

        cmd = Twist()

        cmd.linear.x = linear_velocity
        cmd.angular.z = angular_velocity

        # --------------------------------------------------
        # Send command to TurtleBot3
        # --------------------------------------------------

        self.cmd_pub.publish(cmd)

        # --------------------------------------------------
        # Display information
        # --------------------------------------------------

        self.get_logger().info(
            f"Pose: "
            f"({self.current_x:.2f}, "
            f"{self.current_y:.2f}) | "
            f"Goal: "
            f"({self.goal_x:.2f}, "
            f"{self.goal_y:.2f}) | "
            f"Distance: {distance:.2f} | "
            f"v={linear_velocity:.2f} | "
            f"w={angular_velocity:.2f}"
        )


def main(args=None):

    rclpy.init(args=args)

    node = PointToPointGTSAM()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        # Stop robot before exiting
        cmd = Twist()

        cmd.linear.x = 0.0
        cmd.angular.z = 0.0

        node.cmd_pub.publish(cmd)

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':
    main()
