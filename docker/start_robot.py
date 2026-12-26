#!/usr/bin/env python3
"""Steps 4 and 5 of the README: start the legged controller, let the robot stand up, and type the gait `flying_trot`.

The gait goes through the keyboard node of OCS2: its subscriber accepts UDPROS only, which rospy cannot publish.
"""
import subprocess
import sys

import rospy
from controller_manager_msgs.srv import ListControllers, SwitchController, SwitchControllerRequest
from ocs2_msgs.msg import mpc_observation

GAIT_NODE = ["rosrun", "ocs2_legged_robot_ros", "legged_robot_gait_command"]


def main():
    name = rospy.myargv()[1]
    rospy.init_node("start_robot")
    rospy.wait_for_service("/controller_manager/list_controllers", 120)
    listing = rospy.ServiceProxy("/controller_manager/list_controllers", ListControllers)
    while not rospy.is_shutdown() and name not in [c.name for c in listing().controller]:
        rospy.sleep(0.05)
    req = SwitchControllerRequest(start_controllers=[name], strictness=SwitchControllerRequest.BEST_EFFORT)
    if not rospy.ServiceProxy("/controller_manager/switch_controller", SwitchController)(req).ok:
        print("[demo] the controller did not start")
        return 1
    rospy.wait_for_message("/legged_robot_mpc_observation", mpc_observation, 60)
    rospy.sleep(2.0)
    keyboard = subprocess.Popen(GAIT_NODE, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                stderr=subprocess.DEVNULL, text=True)
    rospy.sleep(2.0)
    keyboard.stdin.write("flying_trot\n")
    keyboard.stdin.flush()
    rospy.sleep(3.0)
    subprocess.run(["rosnode", "kill", "/legged_robot_mpc_mode_schedule"], stdout=subprocess.DEVNULL, check=False)
    keyboard.kill()
    print("[demo] controller running, gait flying_trot")
    return 0


if __name__ == "__main__":
    sys.exit(main())
