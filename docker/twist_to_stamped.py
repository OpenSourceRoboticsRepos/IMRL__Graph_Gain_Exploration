#!/usr/bin/env python3
"""Relay geometry_msgs/Twist (/cmd_vel_twist, published by the repository's modified pathFollower)
to geometry_msgs/TwistStamped (/cmd_vel, expected by the CMU vehicleSimulator)."""
import rospy
from geometry_msgs.msg import Twist, TwistStamped

rospy.init_node('twist_to_stamped')
pub = rospy.Publisher('/cmd_vel', TwistStamped, queue_size=5)

def cb(m):
    out = TwistStamped()
    out.header.stamp = rospy.Time.now()
    out.header.frame_id = 'vehicle'
    out.twist = m
    pub.publish(out)

rospy.Subscriber('/cmd_vel_twist', Twist, cb, queue_size=5)
rospy.spin()
