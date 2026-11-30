
import math

import rclpy
from rclpy.node import Node
from rclpy.time import Time

from nav_msgs.msg import Path
from std_msgs.msg import Float64, Bool, Int32
from geometry_msgs.msg import Twist

from tf2_ros import (
    Buffer,
    TransformListener,
    TransformException
)

from .los_core import LOSGuidance, wrap


class LOSNode(Node):

    def __init__(self):
        super().__init__('los_node')

        # ==============================
        # 1. ROS PARAMETERS
        # ==============================

        defaults = {
            'delta_h': 0.4,
            'r_switch': 0.03,
            'max_heading_rate': 45.0,
            'max_speed': 0.15,
            'goal_tolerance': 0.10,
            'slowdown_distance': 0.5,
            'max_cross_track': 0.15,
            'rotate_threshold': math.pi / 4
        }

        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.declare_parameter(
            'control_frequency', 20.0
        )

        self.declare_parameter(
            'tf_timeout', 0.5
        )

        # Tham so dieu khien P goc huong
        self.declare_parameter(
            'heading_gain', 3.0
        )

        self.declare_parameter(
            'max_angular_velocity', 1.0
        )

        self.heading_gain = self.get_parameter(
            'heading_gain'
        ).value

        self.max_angular_velocity = self.get_parameter(
            'max_angular_velocity'
        ).value

        frequency = self.get_parameter(
            'control_frequency'
        ).value

        tf_timeout = self.get_parameter(
            'tf_timeout'
        ).value

        # Kiem tra tham so dieu khien
        if not all(
            math.isfinite(v) and v > 0
            for v in (
                self.heading_gain,
                self.max_angular_velocity,
                frequency,
                tf_timeout
            )
        ):
            raise ValueError(
                'Invalid control parameters'
            )

        params = {
            name: self.get_parameter(name).value
            for name in defaults
        }

        self.los = LOSGuidance(**params)

        self.active = False
        self.pending_path = None
        self.last_time = None
        self.last_heading = 0.0

        # ==============================
        # 2. TF LISTENER
        # ==============================

        self.tf_buffer = Buffer(node=self)

        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        # ==============================
        # 3. SUBSCRIBER
        # ==============================

        self.path_sub = self.create_subscription(
            Path,
            '/plan',
            self.path_callback,
            10
        )

        # ==============================
        # 4. PUBLISHERS
        # ==============================

        self.velocity_pub = self.create_publisher(
            Float64, '/los/velocity_ref', 10
        )

        self.heading_pub = self.create_publisher(
            Float64, '/los/heading_ref', 10
        )

        self.cte_pub = self.create_publisher(
            Float64, '/los/cross_track_error', 10
        )

        self.distance_pub = self.create_publisher(
            Float64, '/los/goal_distance', 10
        )

        self.segment_pub = self.create_publisher(
            Int32, '/los/segment_index', 10
        )

        self.goal_pub = self.create_publisher(
            Bool, '/los/goal_reached', 10
        )

        self.active_pub = self.create_publisher(
            Bool, '/los/active', 10
        )

        # Goc huong sai lech
        self.heading_error_pub = self.create_publisher(
            Float64, '/los/heading_error', 10
        )

        # Lenh van toc dieu khien AGV
        self.cmd_pub = self.create_publisher(
            Twist, '/los/cmd_vel', 10
        )

        # ==============================
        # 5. CONTROL TIMER
        # ==============================

        self.timer = self.create_timer(
            1.0 / frequency,
            self.control_loop
        )

        self.get_logger().info(
            'LOS Guidance node started'
        )

        self.get_logger().info(
            f'Heading gain: {self.heading_gain}'
        )

        self.get_logger().info(
            f'Max angular velocity: '
            f'{self.max_angular_velocity} rad/s'
        )

        # ==============================
        # 6. RECEIVE A* PATH
        # ==============================

    def path_callback(self, msg):

        self.active = False
        self.pending_path = None
        self.stop()

        self.goal_pub.publish(
            Bool(data=False)
        )

        if msg.header.frame_id != 'map':
            self.get_logger().warn(
                'Path frame must be map'
            )
            return

        points = [
            (
                pose.pose.position.x,
                pose.pose.position.y
            )
            for pose in msg.poses
        ]

        if len(points) < 2:
            self.get_logger().warn(
                'Invalid path'
            )
            return

        self.pending_path = points

        self.get_logger().info(
            f'Received A* path: {len(points)} points'
        )

    # ==============================
    # 7. GET ROBOT POSE FROM TF
    # ==============================

    def get_robot_pose(self):

        try:
            tf = self.tf_buffer.lookup_transform(
                'map',
                'base_footprint',
                Time()
            )

        except TransformException:
            return None

        now = self.get_clock().now()

        stamp = Time.from_msg(
            tf.header.stamp,
            clock_type=now.clock_type
        )

        age = (
            now - stamp
        ).nanoseconds / 1e9

        timeout = self.get_parameter(
            'tf_timeout'
        ).value

        if abs(age) > timeout:
            return None

        p = tf.transform.translation
        q = tf.transform.rotation

        yaw = math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y*q.y + q.z*q.z)
        )

        if not all(
            math.isfinite(v)
            for v in (p.x, p.y, yaw)
        ):
            return None

        return p.x, p.y, wrap(yaw)

    # ==============================
    # 8. LOS CONTROL LOOP
    # ==============================

    def control_loop(self):

        now = self.get_clock().now()

        if self.last_time is None:
            self.last_time = now
            self.stop()
            return

        dt = (
            now - self.last_time
        ).nanoseconds / 1e9

        self.last_time = now

        if dt <= 0 or dt > 0.5:
            self.active = False
            self.pending_path = None
            self.stop()
            return

        if not self.active and self.pending_path is None:
            self.stop()
            return

        pose = self.get_robot_pose()

        if pose is None:
            self.active = False
            self.pending_path = None
            self.stop()

            self.get_logger().warn(
                'Localization unavailable. Send new path.'
            )
            return

        x, y, yaw = pose

        # Khoi tao LOS khi nhan duong moi
        if self.pending_path is not None:

            try:
                self.los.set_path(
                    self.pending_path,
                    initial_heading=yaw
                )

            except ValueError as exc:
                self.get_logger().error(str(exc))
                self.pending_path = None
                self.stop()
                return

            self.pending_path = None
            self.active = True

            self.get_logger().info(
                f'LOS active. Path length: '
                f'{self.los.arc[-1]:.3f} m'
            )

        # ==============================
        # 9. LOS GUIDANCE
        # ==============================

        try:
            out = self.los.update(
                x, y, yaw, dt
            )

        except (ValueError, RuntimeError) as exc:
            self.active = False
            self.pending_path = None
            self.stop()

            self.get_logger().error(str(exc))
            return

        self.last_heading = out.heading_ref

        # Publish du lieu giam sat
        self.cte_pub.publish(
            Float64(data=out.cross_track_error)
        )

        self.distance_pub.publish(
            Float64(data=out.goal_distance)
        )

        self.segment_pub.publish(
            Int32(data=out.segment_index)
        )

        self.goal_pub.publish(
            Bool(data=out.goal_reached)
        )

        # Dung xe khi den dich
        if out.goal_reached:

            self.active = False
            self.stop()

            self.get_logger().info(
                f'Goal reached. Error: '
                f'{out.goal_distance:.3f} m'
            )

            return

        # ==============================
        # 10. HEADING P CONTROLLER
        # ==============================

        # Sai so goc huong
        heading_error = wrap(
            out.heading_ref - yaw
        )

        # Tinh van toc quay
        angular_velocity = (
            self.heading_gain * heading_error
        )

        # Gioi han van toc quay
        angular_velocity = max(
            -self.max_angular_velocity,
            min(
                angular_velocity,
                self.max_angular_velocity
            )
        )

        # Van toc tien do LOS tinh
        linear_velocity = out.velocity_ref

        # ==============================
        # 11. PUBLISH CONTROL COMMAND
        # ==============================

        cmd = Twist()

        cmd.linear.x = linear_velocity
        cmd.angular.z = angular_velocity

        self.cmd_pub.publish(cmd)

        # Publish tin hieu tham chieu
        self.heading_pub.publish(
            Float64(data=out.heading_ref)
        )

        self.velocity_pub.publish(
            Float64(data=linear_velocity)
        )

        self.heading_error_pub.publish(
            Float64(data=heading_error)
        )

        self.active_pub.publish(
            Bool(data=True)
        )

    # ==============================
    # 12. STOP
    # ==============================

    def stop(self):

        self.active_pub.publish(
            Bool(data=False)
        )

        self.velocity_pub.publish(
            Float64(data=0.0)
        )

        self.heading_pub.publish(
            Float64(data=self.last_heading)
        )

        # Dung ca van toc tien va van toc quay
        self.cmd_pub.publish(Twist())


def main(args=None):

    rclpy.init(args=args)

    node = LOSNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        if rclpy.ok():
            node.stop()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
