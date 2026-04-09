import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from nav2_simple_commander.robot_navigator import BasicNavigator
import tf2_ros
import math
import time


class FollowPersonNav2(Node):

    def __init__(self):
        super().__init__('follow_person_nav2')

        # ===== PARAMETERS =====
        self.declare_parameter('camera_fov_deg', 60.0)
        self.declare_parameter('image_width', 320)
        self.declare_parameter('desired_distance', 1.0)
        self.declare_parameter('distance_k', 135.0)
        self.declare_parameter('goal_update_period', 0.6)
        self.declare_parameter('lost_timeout', 0.8)

        # Tuning
        self.declare_parameter('k_ang', 0.5)
        self.declare_parameter('max_ang_step', 0.6)
        self.declare_parameter('center_deadband', 0.075)
        self.declare_parameter('forward_gain', 0.7)

        self.fov_rad = math.radians(self.get_parameter('camera_fov_deg').value)
        self.img_width = self.get_parameter('image_width').value
        self.desired_distance = self.get_parameter('desired_distance').value
        self.k = self.get_parameter('distance_k').value
        self.goal_period = self.get_parameter('goal_update_period').value
        self.lost_timeout = self.get_parameter('lost_timeout').value

        self.k_ang = self.get_parameter('k_ang').value
        self.max_ang_step = self.get_parameter('max_ang_step').value
        self.deadband = self.get_parameter('center_deadband').value
        self.forward_gain = self.get_parameter('forward_gain').value

        # ===== NAV2 =====
        self.navigator = BasicNavigator()
        self.navigator.waitUntilNav2Active()

        # ===== TF =====
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ===== STATE =====
        self.follow_enabled = False
        self.selected_id = None
        self.current_target = None
        self.last_seen = 0.0

        # ===== SUBSCRIBERS =====
        self.create_subscription(String, '/detected_persons', self.persons_callback, 10)
        self.create_subscription(String, '/follow_command', self.command_callback, 10)

        self.timer = self.create_timer(self.goal_period, self.update_goal)

        self.get_logger().info("FollowPersonNav2 (Final Architecture) Ready")

    # ------------------------------------------------
    def command_callback(self, msg: String):
        cmd = msg.data.strip()

        if cmd.startswith("start:"):
            try:
                person_id = int(cmd.split(":")[1])
                self.selected_id = person_id
                self.follow_enabled = True
                self.navigator.cancelTask()
                self.get_logger().info(f"Following person ID {person_id}")
            except:
                self.get_logger().warn("Invalid start command")

        elif cmd == "stop":
            self.follow_enabled = False
            self.selected_id = None
            self.current_target = None
            self.navigator.cancelTask()
            self.get_logger().info("Follow stopped")

    # ------------------------------------------------
    def persons_callback(self, msg: String):

        if not self.follow_enabled or self.selected_id is None:
            return

        if msg.data == "":
            return

        persons = msg.data.split(";")

        found = False

        for person in persons:
            parts = person.split(",")
            if len(parts) != 4:
                continue

            pid = int(parts[0])

            if pid == self.selected_id:
                cx = float(parts[1])
                width = float(parts[2])

                self.current_target = (cx, width)
                self.last_seen = time.time()
                found = True
                break

        if not found:
            # Selected ID not in frame
            self.current_target = None

    # ------------------------------------------------
    def update_goal(self):

        if not self.follow_enabled or self.current_target is None:
            return

        if time.time() - self.last_seen > self.lost_timeout:
            self.get_logger().info("Selected person lost")
            self.navigator.cancelTask()
            self.current_target = None
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                self.get_clock().now()
            )

            robot_x = transform.transform.translation.x
            robot_y = transform.transform.translation.y
            robot_yaw = self.get_yaw(transform.transform.rotation)

            cx, width_norm = self.current_target

            # Angle from image
            angle = -(cx - 0.5) * self.fov_rad

            if abs(cx - 0.5) < self.deadband:
                angle = 0.0

            angular_step = self.k_ang * angle
            angular_step = max(min(angular_step, self.max_ang_step),
                               -self.max_ang_step)

            # Distance estimation
            pixel_width = max(width_norm * self.img_width, 1.0)
            distance = self.k / pixel_width
            forward_error = distance - self.desired_distance
            forward = max(self.forward_gain * forward_error, 0.0)

            if abs(angle) > 0.1:
                forward *= 0.4

            goal_yaw = robot_yaw + angular_step

            goal_x = robot_x + forward * math.cos(goal_yaw)
            goal_y = robot_y + forward * math.sin(goal_yaw)

            goal = PoseStamped()
            goal.header.frame_id = 'map'
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.pose.position.x = goal_x
            goal.pose.position.y = goal_y
            goal.pose.orientation.z = math.sin(goal_yaw / 2.0)
            goal.pose.orientation.w = math.cos(goal_yaw / 2.0)

            self.navigator.goToPose(goal)

        except Exception as e:
            self.get_logger().warn(f"TF error: {e}")

    # ------------------------------------------------
    def get_yaw(self, q):
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    # ------------------------------------------------
    def destroy_node(self):
        self.navigator.cancelTask()
        super().destroy_node()


def main():
    rclpy.init()
    node = FollowPersonNav2()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()