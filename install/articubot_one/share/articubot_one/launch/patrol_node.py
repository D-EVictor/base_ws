#!/usr/bin/env python3

import rclpy
import time
from math import sin, cos

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator
from std_msgs.msg import String


def make_pose(x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = sin(yaw / 2.0)
    pose.pose.orientation.w = cos(yaw / 2.0)
    return pose


# ------------------ GLOBAL MODE STATE ------------------
current_mode = 'PATROL'


def mode_callback(msg: String):
    global current_mode
    current_mode = msg.data


def main():
    global current_mode

    rclpy.init()
    nav = BasicNavigator()

    # ---- Subscribe to behavior mode ----
    nav.create_subscription(
        String,
        '/behavior_mode',
        mode_callback,
        10
    )

    # ---- Waypoints ----
    waypoints = [
        make_pose(-1.17615, -0.48768, 0.0),
        make_pose( 0.72601,  0.92802, 1.57),
        make_pose(-0.99152,  3.49358, 3.14),
    ]

    print("⏳ Waiting for Nav2 to become active...")
    nav.waitUntilNav2Active()
    print("✅ Nav2 active. Patrol ready.")

    wp_index = 0

    while rclpy.ok():

        # ---- Not in PATROL → stay idle ----
        if current_mode != 'PATROL':
            nav.cancelTask()
            rclpy.spin_once(nav, timeout_sec=0.1)
            time.sleep(0.1)
            continue

        # ---- Select waypoint ----
        wp = waypoints[wp_index]
        print(f"➡️  PATROL: Going to waypoint {wp_index + 1}")

        nav.goToPose(wp)

        # ---- Monitor navigation ----
        while rclpy.ok() and not nav.isTaskComplete():

            # Mode switched? Cancel immediately
            if current_mode != 'PATROL':
                print("⛔ Patrol paused (FOLLOW mode)")
                nav.cancelTask()
                break

            rclpy.spin_once(nav, timeout_sec=0.1)

        # ---- Next waypoint ----
        wp_index = (wp_index + 1) % len(waypoints)
        time.sleep(0.3)   # prevents action overlap


if __name__ == '__main__':
    main()