#!/usr/bin/env python3
"""Publish /clock at a fraction of real time, so that a loaded or slow CPU keeps the planner's 10 Hz loop in simulated time."""
import sys
import time

import rospy
from rosgraph_msgs.msg import Clock


def main():
    rate, step = float(rospy.myargv()[1]), 0.005
    rospy.init_node("slow_clock", disable_rostime=True)
    pub = rospy.Publisher("/clock", Clock, queue_size=10)
    now, wake = 1000.0, time.monotonic()
    while not rospy.is_shutdown():
        now += step
        pub.publish(Clock(rospy.Time.from_sec(now)))
        wake += step / rate
        time.sleep(max(0.0, wake - time.monotonic()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
