#!/usr/bin/env python3

import rclpy
import time
from math import sin, cos
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator


def make_pose(x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = sin(yaw / 2.0)
    pose.pose.orientation.w = cos(yaw / 2.0)
    return pose


def main():
    rclpy.init()
    nav = BasicNavigator()

    waypoints = [
        make_pose(4.968912, 9.266456, 0.0),
        make_pose(4.671397, 17.974615, 0.0),
        make_pose(5.661684, 29.165052, 0.0),
        make_pose(6.036961, 8.547595, 0.0),
    ]

    print("Waiting for Nav2 to become active...")
    nav.waitUntilNav2Active()
    print("Nav2 active. Starting patrol.")

    while rclpy.ok():
        for wp in waypoints:
            print(f"→ Going to waypoint: ({wp.pose.position.x:.2f}, {wp.pose.position.y:.2f})")

            nav.followWaypoints([wp])

            while rclpy.ok() and not nav.isTaskComplete():
                rclpy.spin_once(nav, timeout_sec=0.1)

            time.sleep(0.3)   # IMPORTANT: prevents action overlap


if __name__ == '__main__':
    main()