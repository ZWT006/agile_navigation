#!/usr/bin/env python3
"""Put the authors' fake_robot at the start pose, then pass it the planner's pose sequences.

fake_robot starts at (0,0) and jumps to the second pose of each sequence. It crashes on an empty sequence, which the planner
publishes when it brakes in front of an obstacle, so empty sequences are not passed on (the robot then stands still).
"""
import math
import sys

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path


def main():
    x, y, yaw = (float(v) for v in rospy.myargv()[1:4])
    rospy.init_node("place_robot")
    pub = rospy.Publisher("/nav_seq_vis_checked", Path, queue_size=1)
    pose = PoseStamped()
    pose.pose.position.x, pose.pose.position.y = x, y
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(math.radians(yaw) / 2), math.cos(math.radians(yaw) / 2)
    while not rospy.is_shutdown():
        pub.publish(Path(poses=[pose, pose]))
        odom = rospy.wait_for_message("/ground_truth/state", Odometry, 30).pose.pose.position
        if abs(odom.x - x) + abs(odom.y - y) < 1e-6:
            break
    rospy.Subscriber("/nav_seq_vis", Path, lambda msg: pub.publish(msg) if len(msg.poses) > 1 else None, queue_size=1)
    rospy.set_param("/robot_placed", True)
    rospy.spin()
    return 0


if __name__ == "__main__":
    sys.exit(main())
