#!/usr/bin/env python3
"""Simulation stand-in for the repository's modified LeGO-LOAM (mapOptmization_loop_iris_submap.cpp), which on the
real robot feeds LidarAtlas with
  /points_indexed  sensor_msgs/PointCloud2, lidar-frame keyframe cloud, header.frame_id = "<submap>:<keyframe>"
  /global_poses    nav_msgs/Path, map-frame keyframe poses of the active submap, pose.header.frame_id = "<submap>:<k>"
and starts a new submap on /next_submap (sent by the exploration node).
Here the keyframes come from the CMU simulator's ground truth: /sensor_scan (scan in the sensor frame) and
/state_estimation_at_scan (sensor pose at that scan), which have identical stamps. A keyframe is taken every
KF_DIST metres or KF_YAW degrees of motion."""
import math, os
import rospy, message_filters
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty

KF_DIST = float(os.environ.get('KF_DIST', '0.5'))
KF_YAW = math.radians(float(os.environ.get('KF_YAW', '15')))

class Node:
    def __init__(self):
        self.pub_pts = rospy.Publisher('/points_indexed', PointCloud2, queue_size=20)
        self.pub_poses = rospy.Publisher('/global_poses', Path, queue_size=2)
        self.submap = 0
        self.poses = []          # active submap keyframe poses
        self.last = None
        self.n = 0
        rospy.Subscriber('/next_submap', Empty, self.next_submap)
        s1 = message_filters.Subscriber('/sensor_scan', PointCloud2)
        s2 = message_filters.Subscriber('/state_estimation_at_scan', Odometry)
        sync = message_filters.TimeSynchronizer([s1, s2], 20)
        sync.registerCallback(self.cb)

    def next_submap(self, _):
        if self.poses:
            self.submap += 1
            self.poses = []
            rospy.loginfo('gt_keyframes: new submap %d', self.submap)

    @staticmethod
    def yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def cb(self, cloud, odom):
        p = odom.pose.pose
        if self.last is not None:
            lp = self.last
            d = math.hypot(p.position.x - lp.position.x, p.position.y - lp.position.y)
            dy = abs((self.yaw(p.orientation) - self.yaw(lp.orientation) + math.pi) % (2 * math.pi) - math.pi)
            if d < KF_DIST and dy < KF_YAW:
                return
        self.last = p
        tag = '%d:%d' % (self.submap, len(self.poses))
        cloud.header.frame_id = tag          # stamp kept: the virtual scan is synced with /state_estimation_at_scan
        self.pub_pts.publish(cloud)
        ps = PoseStamped()
        ps.header.frame_id = tag
        ps.header.stamp = cloud.header.stamp
        ps.pose = p
        self.poses.append(ps)
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = cloud.header.stamp
        path.poses = self.poses
        self.pub_poses.publish(path)
        self.n += 1

if __name__ == '__main__':
    rospy.init_node('gt_keyframes')
    Node()
    rospy.spin()
