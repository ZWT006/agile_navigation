#!/usr/bin/env python3
"""Send the goal, record the robot until the planner reports the goal, and compare the run with Table I of the paper."""
import argparse
import csv
import json
import math
import sys

import cv2
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Log
from visualization_msgs.msg import MarkerArray

PAPER = {"time_s": 40.1, "v_ave": 1.0024, "w_ave": 0.5673, "v_max": 1.6819, "w_max": 3.0731}
TOL = 0.25
BODY = (0.50, 0.30)  # length and width of the Unitree A1 body, m


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Monitor:
    def __init__(self):
        self.odom = []
        self.goal_t = None
        self.reached = None
        self.failed = 0
        self.need_goal = True
        self.brakes = 0
        self.gave_up = False
        self.nlopt = 0
        self.replans = 0
        self.nav_unsafe = 0
        self.accepted = 0
        self.rejected = 0
        self.loops = []
        self.pub = rospy.Publisher("/goal_pose", Path, queue_size=1)
        rospy.Subscriber("/ground_truth/state", Odometry, self.on_odom, queue_size=200)
        rospy.Subscriber("/rosout", Log, self.on_log, queue_size=1000)
        # the planner publishes this once per loop: its real rate
        rospy.Subscriber("/swift_planner_node/robot_vis", MarkerArray, self.on_loop, queue_size=100)

    def on_loop(self, _):
        self.loops.append(rospy.Time.now().to_sec())

    def on_odom(self, msg):
        if self.odom and msg.header.stamp.to_sec() - self.odom[-1][0] < 0.01:
            return
        p = msg.pose.pose.position
        self.odom.append((msg.header.stamp.to_sec(), p.x, p.y, p.z, yaw_of(msg.pose.pose.orientation)))

    def on_log(self, msg):
        if "swift_planner" not in msg.name or self.goal_t is None:
            return
        text = msg.msg
        if "reach goal" in text and self.reached is None:
            self.reached = msg.header.stamp.to_sec()
        elif "Your can reset goal" in text:
            self.failed += 1
            self.need_goal = True
        elif "braking!!!" in text:
            self.brakes += 1
        elif "tracking failed" in text:
            self.gave_up = True
        elif "OSQP success" in text:
            self.accepted += 1
        elif "OSQP failed" in text:
            self.rejected += 1
        elif "NLoptopt trajectory" in text:
            self.nlopt += 1
        elif "is not feasible" in text:
            self.replans += 1
        elif "NavSeqCheck failed" in text and "PlannerNode" in text:
            self.nav_unsafe += 1

    def stopped_for(self, seconds):
        """True if the robot stayed within 5 cm during the last seconds."""
        t, x, y = self.odom[-1][:3]
        recent = [o for o in self.odom[-500:] if o[0] > t - seconds]
        return t - self.odom[0][0] > seconds and all(math.hypot(o[1] - x, o[2] - y) < 0.05 for o in recent)

    def send(self, goal):
        msg = Path()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "world"
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = goal[0], goal[1]
        pose.pose.orientation.z = math.sin(math.radians(goal[2]) / 2)
        pose.pose.orientation.w = math.cos(math.radians(goal[2]) / 2)
        msg.poses.append(pose)
        self.pub.publish(msg)


def footprint_hits(img, origin, x, y, yaw):
    """Fraction of the body rectangle that lies on obstacle pixels."""
    u, v = np.meshgrid(np.linspace(-0.5, 0.5, 21) * BODY[0], np.linspace(-0.5, 0.5, 13) * BODY[1])
    px = ((x + u * math.cos(yaw) - v * math.sin(yaw) + origin[0]) * 100).astype(int)
    py = ((y + u * math.sin(yaw) + v * math.cos(yaw) + origin[1]) * 100).astype(int)
    px, py = np.clip(px, 0, img.shape[1] - 1), np.clip(py, 0, img.shape[0] - 1)
    return float((img[py, px] < 128).mean())


def evaluate(data, goal_t, end_t, map_png, origin, limits):
    data = data[(data[:, 0] >= goal_t) & (data[:, 0] <= end_t)]
    data = data[np.concatenate([[True], np.diff(data[:, 0]) > 0])]
    # 10 Hz samples; speeds over windows of 0.3 s
    t = np.arange(data[0, 0], data[-1, 0], 0.1)
    x, y, z = (np.interp(t, data[:, 0], data[:, i]) for i in (1, 2, 3))
    q = np.interp(t, data[:, 0], np.unwrap(data[:, 4]))
    k = 3
    vx, vy, w = ((a[k:] - a[:-k]) / (0.1 * k) for a in (x, y, q))
    speed = np.hypot(vx, vy)
    qm = (q[k:] + q[:-k]) / 2
    ellipse = ((vx * np.cos(qm) + vy * np.sin(qm)) / limits[0]) ** 2 + ((-vx * np.sin(qm) + vy * np.cos(qm)) / limits[1]) ** 2
    img = cv2.imread(map_png, cv2.IMREAD_GRAYSCALE)
    dist = cv2.distanceTransform((img >= 128).astype(np.uint8), cv2.DIST_L2, 5) / 100.0
    px = np.clip(((x + origin[0]) * 100).astype(int), 0, img.shape[1] - 1)
    py = np.clip(((y + origin[1]) * 100).astype(int), 0, img.shape[0] - 1)
    total = end_t - goal_t
    length = float(np.hypot(np.diff(x), np.diff(y)).sum())
    return {"time_s": total, "path_m": length, "v_ave": length / total, "w_ave": float(np.abs(w).mean()),
            "v_max": float(speed.max()), "w_max": float(np.abs(w).max()), "min_clearance_m": float(dist[py, px].min()),
            "max_body_overlap": max(footprint_hits(img, origin, *p) for p in zip(x, y, q)), "min_height_m": float(z.min()),
            "ellipse_violation": float((ellipse > 1).mean())}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--goal", nargs=3, type=float, default=[-17.61, 0.10, 173])
    ap.add_argument("--origin", nargs=2, type=float, default=[20.0, 4.0], help="map origin (m from the image corner)")
    ap.add_argument("--map", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--timeout", type=float, default=240)
    ap.add_argument("--settle", type=float, default=3)
    ap.add_argument("--max-goals", type=int, default=1000)
    ap.add_argument("--fall-height", type=float, default=-1)
    ap.add_argument("--limits", nargs=2, type=float, default=[2.0, 1.0])
    args = ap.parse_args(rospy.myargv()[1:])
    rospy.init_node("monitor")
    mon = Monitor()
    while not rospy.is_shutdown() and (len(mon.odom) < 20 or mon.pub.get_num_connections() == 0):
        rospy.sleep(0.1)
    rospy.sleep(args.settle)
    goals_sent, last_goal, status, begin, home = 0, 0.0, "timeout", rospy.Time.now().to_sec(), None
    while not rospy.is_shutdown():
        now = rospy.Time.now().to_sec()
        if mon.stopped_for(3.0) and now - last_goal > 3.0:
            mon.need_goal = True
        if mon.need_goal and goals_sent < args.max_goals:
            # the planner asks for a new goal after a failed search; the clock restarts only if the robot has not moved
            if home is None or math.dist(home, mon.odom[-1][1:3]) < 0.3:
                mon.goal_t, home = now, mon.odom[-1][1:3]
            mon.need_goal = False
            last_goal = now
            goals_sent += 1
            mon.send(args.goal)
        if mon.reached:
            status = "reached"
            break
        if mon.gave_up or (mon.need_goal and goals_sent >= args.max_goals):
            status = "planner gave up"
            break
        if args.fall_height > 0 and mon.odom[-1][3] < args.fall_height:
            status = "robot fell"
            break
        if now - begin > args.timeout:
            break
        rospy.sleep(0.05)
    data = np.array(mon.odom)
    res = evaluate(data, mon.goal_t, mon.reached or rospy.Time.now().to_sec(), args.map, args.origin, args.limits)
    end = data[-1]
    res.update(status=status, goals_sent=goals_sent, goal_error_m=math.hypot(end[1] - args.goal[0], end[2] - args.goal[1]),
               nlopt_solutions=mon.nlopt, replans=mon.replans, brakes=mon.brakes, nav_seq_unsafe=mon.nav_unsafe,
               smoothed_accepted=mon.accepted, smoothed_rejected=mon.rejected)
    loops = np.diff([t for t in mon.loops if t >= mon.goal_t])
    if len(loops):
        res.update(loop_hz=float(1 / loops.mean()), loop_late=float((loops > 0.15).mean()))
    res["criteria"] = {"goal": status == "reached", "no_collision": res["min_clearance_m"] > 0,
                       "time": abs(res["time_s"] / PAPER["time_s"] - 1) <= TOL,
                       "mean_speed": abs(res["v_ave"] / PAPER["v_ave"] - 1) <= TOL}
    res["pass"] = all(res["criteria"].values())
    with open(args.out + ".csv", "w", newline="") as f:
        csv.writer(f).writerows([("t", "x", "y", "z", "yaw")] + [tuple(round(v, 4) for v in r) for r in mon.odom])
    with open(args.out + ".json", "w") as f:
        json.dump(res, f, indent=1)
    print("[demo] " + " ".join(f"{k}={v:.3f}" if isinstance(v, float) else f"{k}={v}" for k, v in res.items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
