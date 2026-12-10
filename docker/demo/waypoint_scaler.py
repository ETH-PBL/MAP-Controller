#!/usr/bin/env python3
"""Republish /global_waypoints_raw on /global_waypoints with vx_mps scaled by ~scale (paper: C_glob)."""
import rospy
from f110_msgs.msg import WpntArray

rospy.init_node('waypoint_scaler')
scale = float(rospy.get_param('~scale', 1.0))
pub = rospy.Publisher('/global_waypoints', WpntArray, queue_size=10, latch=True)
announced = [False]

def cb(msg):
    for w in msg.wpnts:
        w.vx_mps *= scale
        w.ax_mps2 *= scale * scale
    if not announced[0]:
        v = [w.vx_mps for w in msg.wpnts]
        rospy.loginfo('[scaler] %d waypoints, scale %.2f -> vx min %.2f max %.2f m/s',
                      len(v), scale, min(v), max(v))
        announced[0] = True
    pub.publish(msg)

rospy.Subscriber('/global_waypoints_raw', WpntArray, cb)
rospy.spin()
