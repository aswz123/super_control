#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import sys

import rospy
from geometry_msgs.msg import PoseStamped


def yaw_to_quaternion(yaw_rad):
    half = yaw_rad * 0.5
    return (0.0, 0.0, math.sin(half), math.cos(half))


def main():
    rospy.init_node("manual_goal_sender", anonymous=False)

    goal_topic = rospy.get_param("~goal_topic", "/move_base_simple/goal")
    frame_id = rospy.get_param("~frame_id", "map")
    default_z = float(rospy.get_param("~default_z", 2.0))
    queue_size = int(rospy.get_param("~queue_size", 5))

    pub = rospy.Publisher(goal_topic, PoseStamped, queue_size=queue_size)

    rospy.loginfo("manual_goal_sender started")
    rospy.loginfo("Publishing to: %s", goal_topic)
    rospy.loginfo("Frame: %s, default_z: %.2f", frame_id, default_z)
    rospy.loginfo("Input format: x y [z] [yaw_deg]")
    rospy.loginfo("Example: 10 5 2 90")
    rospy.loginfo("Tip: yaw_deg > 0 enables M-TARE manual follow; yaw_deg <= 0 disables it")

    while not rospy.is_shutdown():
        try:
            raw = input("goal> ").strip()
        except EOFError:
            rospy.loginfo("EOF received, exiting manual_goal_sender")
            break
        except KeyboardInterrupt:
            rospy.loginfo("Interrupted, exiting manual_goal_sender")
            break

        if not raw:
            continue

        text = raw.lower()
        if text in ("q", "quit", "exit"):
            rospy.loginfo("Exit command received")
            break

        parts = raw.split()
        if len(parts) < 2 or len(parts) > 4:
            rospy.logwarn("Invalid input. Use: x y [z] [yaw_deg]")
            continue

        try:
            x = float(parts[0])
            y = float(parts[1])
            z = default_z if len(parts) < 3 else float(parts[2])
            yaw_deg = 1.0 if len(parts) < 4 else float(parts[3])
        except ValueError:
            rospy.logwarn("Parse failed. Please input numeric values.")
            continue

        yaw_rad = math.radians(yaw_deg)
        qx, qy, qz, qw = yaw_to_quaternion(yaw_rad)

        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = frame_id
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw

        pub.publish(msg)
        rospy.loginfo(
            "Published goal: x=%.2f y=%.2f z=%.2f yaw=%.1f deg -> %s",
            x,
            y,
            z,
            yaw_deg,
            goal_topic,
        )

    rospy.loginfo("manual_goal_sender stopped")


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
    except Exception as exc:
        sys.stderr.write("manual_goal_sender error: %s\n" % str(exc))
        raise
