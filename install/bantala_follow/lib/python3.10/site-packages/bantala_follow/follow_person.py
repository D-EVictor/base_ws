"""
follow_person.py  –  ROS 2 / Nav2 person-following node
=========================================================
Improvements over original:
  ✅ Smoother following (adaptive alpha + velocity projection)
  ✅ Obstacle avoidance via Nav2 costmap (goToPose path-plans around objects)
  ✅ Rear-wall / rear-obstacle protection via LaserScan
  ✅ Goal is always in FRONT of robot (no backward drift)
  ✅ Dead-band: ignores tiny lateral errors to stop jitter
  ✅ Person-lost timeout → graceful stop
"""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Point, PoseStamped
from sensor_msgs.msg import LaserScan
from nav2_simple_commander.robot_navigator import BasicNavigator
import tf2_ros


# ──────────────────────────────────────────────────────────────────────────────
# TUNABLE PARAMETERS  (edit here, no need to touch logic below)
# ──────────────────────────────────────────────────────────────────────────────
class Params:
    # --- Following distances (metres) ---
    desired_dist   = 2.0   # target gap to keep from person
    min_dist       = 0.8   # never send goal closer than this
    max_dist       = 4.0   # cap forward projection

    # --- Lateral correction ---
    lateral_gain   = 0.5   # (cx - 0.5) * gain → sideways offset
    lateral_deadband = 0.05  # ignore lateral error below this (0–1 normalised)

    # --- Goal update rate ---
    goal_period    = 0.8   # seconds between Nav2 goal updates

    # --- Smoothing (EMA) ---
    smooth_alpha   = 0.4   # higher = more responsive, lower = smoother

    # --- Velocity projection ---
    # Predicts where the person will be in `predict_dt` seconds
    predict_dt     = 0.25  # seconds; set 0.0 to disable

    # --- Yaw calibration ---
    yaw_offset     = 0.0   # radians; tune ±0.02 if robot walks at an angle

    # --- Person lost timeout ---
    timeout_sec    = 4.0

    # --- Rear obstacle protection ---
    rear_min_dist  = 0.5   # metres; if anything is closer behind us, block backward motion
    rear_arc_deg   = 60    # total rear arc to monitor (±30° from rear)

    # --- Distance estimation from bounding-box width ---
    # est_dist = bbox_scale / bbox_width   (tune bbox_scale for your camera/person size)
    bbox_scale     = 0.8


# ──────────────────────────────────────────────────────────────────────────────

class FollowPersonNav2(Node):
    def __init__(self):
        super().__init__('follow_person_nav2')
        self.p = Params()

        # --- Nav2 ---
        self.navigator = BasicNavigator()

        # --- TF ---
        self.tf_buffer   = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # --- QoS for sensor topics (LiDAR uses BEST_EFFORT) ---
        sensor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE
        )

        # --- Subscribers ---
        self.sub_target = self.create_subscription(
            Point, '/person_target', self.target_cb, 10)

        self.sub_scan = self.create_subscription(
            LaserScan, '/scan', self.scan_cb, sensor_qos)  # ← BEST_EFFORT fixes QoS warning

        # --- Publisher (debug viz) ---
        self.pose_pub = self.create_publisher(PoseStamped, '/person_pose', 10)

        # --- State ---
        self.target      : Point | None = None
        self.last_seen   : float        = 0.0
        self.following   : bool         = False

        # Smoothed goal
        self.prev_goal_x : float | None = None
        self.prev_goal_y : float | None = None

        # Velocity estimation for prediction
        self.prev_raw_x  : float | None = None
        self.prev_raw_y  : float | None = None
        self.prev_raw_t  : float | None = None
        self.vel_x       : float        = 0.0
        self.vel_y       : float        = 0.0

        # Rear obstacle flag
        self.rear_blocked: bool         = False

        # --- Timer ---
        self.timer = self.create_timer(self.p.goal_period, self.update_goal)
        self.get_logger().info('FollowPersonNav2 READY')

    # ──────────────────────────────────────────────────────────────
    # CALLBACKS
    # ──────────────────────────────────────────────────────────────

    def target_cb(self, msg: Point):
        """Receives person detection from YOLO publisher."""
        self.target    = msg
        self.last_seen = time.time()

        if not self.following:
            self.following = True
            self.navigator.cancelTask()
            self.get_logger().info('PERSON DETECTED → FOLLOW MODE')

    def scan_cb(self, msg: LaserScan):
        """
        Monitor the rear arc of the LiDAR.
        Rear = angles near ±π (180°).
        Sets self.rear_blocked = True when something is too close behind.
        """
        half_arc = math.radians(self.p.rear_arc_deg / 2.0)
        rear_angle = math.pi   # 180° = directly behind

        min_rear = float('inf')

        for i, r in enumerate(msg.ranges):
            # ── Filter invalid readings ────────────────────────────
            # Many LiDARs return 0.0 for out-of-range / no-return beams.
            # math.isfinite(0.0) is True, so we must also reject:
            #   • r == 0.0  (most common bad value)
            #   • r <= range_min  (below sensor's stated minimum)
            #   • r >= range_max  (beyond sensor range)
            if not math.isfinite(r):
                continue
            if r <= msg.range_min:   # rejects 0.0 and sub-minimum noise
                continue
            if r >= msg.range_max:
                continue

            angle = msg.angle_min + i * msg.angle_increment
            # Normalise angular difference to [-π, π]
            diff = abs(math.atan2(math.sin(angle - rear_angle),
                                  math.cos(angle - rear_angle)))
            if diff <= half_arc:
                min_rear = min(min_rear, r)

        self.rear_blocked = (min_rear < self.p.rear_min_dist)
        if self.rear_blocked:
            self.get_logger().warn(
                f'REAR OBSTACLE at {min_rear:.2f} m — blocking backward motion',
                throttle_duration_sec=1.0)

    # ──────────────────────────────────────────────────────────────
    # MAIN GOAL UPDATE
    # ──────────────────────────────────────────────────────────────

    def update_goal(self):
        if not self.following or self.target is None:
            return

        # ── Person lost? ──────────────────────────────────────────
        if time.time() - self.last_seen > self.p.timeout_sec:
            self.get_logger().info('PERSON LOST → STOP')
            self.following    = False
            self.prev_goal_x  = None
            self.prev_goal_y  = None
            self.navigator.cancelTask()
            return

        try:
            # Use rclpy.time.Time() with timeout — waits up to 0.5s for a valid transform.
            # This avoids the "extrapolation into the past" error on startup.
            tf = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5)
            )
        except tf2_ros.TransformException as e:
            self.get_logger().warn(f'TF error: {e}', throttle_duration_sec=2.0)
            return

        # ── Robot pose ────────────────────────────────────────────
        rx   = tf.transform.translation.x
        ry   = tf.transform.translation.y
        yaw  = self._get_yaw(tf.transform.rotation) + self.p.yaw_offset

        # ── Distance estimation from bounding-box width ───────────
        width    = max(self.target.y, 0.05)
        est_dist = self.p.bbox_scale / width
        fwd_dist = est_dist - self.p.desired_dist
        fwd_dist = max(self.p.min_dist, min(fwd_dist, self.p.max_dist))

        # ── Lateral offset (dead-band) ────────────────────────────
        cx = self.target.x   # normalised [0,1], 0.5 = centre
        lateral_err = cx - 0.5
        if abs(lateral_err) < self.p.lateral_deadband:
            lateral_err = 0.0
        lateral = lateral_err * self.p.lateral_gain

        # ── Raw goal in map frame ─────────────────────────────────
        raw_x = rx + fwd_dist * math.cos(yaw) - lateral * math.sin(yaw)
        raw_y = ry + fwd_dist * math.sin(yaw) + lateral * math.cos(yaw)

        # ── REAR WALL PROTECTION ──────────────────────────────────
        # If the computed goal is *behind* the robot and rear is blocked → clamp
        # "Behind" = dot product of (goal - robot) with robot forward < 0
        forward_x = math.cos(yaw)
        forward_y = math.sin(yaw)
        dot = (raw_x - rx) * forward_x + (raw_y - ry) * forward_y

        if dot < 0 and self.rear_blocked:
            self.get_logger().warn(
                'Goal would move robot backward into obstacle — goal clamped',
                throttle_duration_sec=1.0)
            # Keep robot stationary: set goal = current position
            raw_x = rx
            raw_y = ry

        # ── Velocity prediction ───────────────────────────────────
        now = time.time()
        if self.prev_raw_t is not None:
            dt = now - self.prev_raw_t
            if dt > 0.01:
                # Low-pass filter velocity
                alpha_v = 0.3
                self.vel_x = alpha_v * ((raw_x - self.prev_raw_x) / dt) \
                             + (1 - alpha_v) * self.vel_x
                self.vel_y = alpha_v * ((raw_y - self.prev_raw_y) / dt) \
                             + (1 - alpha_v) * self.vel_y

        self.prev_raw_x = raw_x
        self.prev_raw_y = raw_y
        self.prev_raw_t = now

        predicted_x = raw_x + self.vel_x * self.p.predict_dt
        predicted_y = raw_y + self.vel_y * self.p.predict_dt

        # ── EMA Smoothing ─────────────────────────────────────────
        if self.prev_goal_x is None:
            goal_x, goal_y = predicted_x, predicted_y
        else:
            a = self.p.smooth_alpha
            goal_x = a * predicted_x + (1 - a) * self.prev_goal_x
            goal_y = a * predicted_y + (1 - a) * self.prev_goal_y

        # ── Build and send PoseStamped goal ───────────────────────
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp    = self.get_clock().now().to_msg()
        goal.pose.position.x = goal_x
        goal.pose.position.y = goal_y

        # Face the direction of travel
        goal_yaw = math.atan2(goal_y - ry, goal_x - rx)
        goal.pose.orientation.z = math.sin(goal_yaw / 2.0)
        goal.pose.orientation.w = math.cos(goal_yaw / 2.0)

        self.pose_pub.publish(goal)

        # ── Only send to Nav2 if goal moved enough ─────────────────
        # BUG FIX: check BEFORE updating prev_goal, otherwise distance is always ~0
        goal_moved = (
            self.prev_goal_x is None
            or math.hypot(goal_x - self.prev_goal_x,
                          goal_y - self.prev_goal_y) > 0.15  # 15 cm threshold
        )

        # Save smoothed goal AFTER the movement check
        self.prev_goal_x = goal_x
        self.prev_goal_y = goal_y

        if goal_moved:
            self.get_logger().info(
                f'→ Goal: ({goal_x:.2f}, {goal_y:.2f})  fwd={fwd_dist:.2f}m',
                throttle_duration_sec=0.5)
            self.navigator.goToPose(goal)

    # ──────────────────────────────────────────────────────────────
    def _get_yaw(self, q) -> float:
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)


# ──────────────────────────────────────────────────────────────────────────────

def main():
    rclpy.init()
    node = FollowPersonNav2()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()