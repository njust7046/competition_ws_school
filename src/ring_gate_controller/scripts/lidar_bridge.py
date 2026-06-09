#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
FAST-LIO → MAVROS 定位桥接

将 FAST-LIO 发布的 /Odometry (nav_msgs/Odometry) 转换为
MAVROS 需要的 /mavros/vision_pose/pose (geometry_msgs/PoseStamped)，
飞控 EKF2 融合此数据作为室内定位源，替代 GPS。

数据流：
  Livox Mid360 → livox_ros_driver2 → /livox/lidar + /livox/imu
                                     ↓
                                  FAST-LIO
                                     ↓
                    /Odometry (nav_msgs/Odometry)
                                     ↓
                          lidar_bridge.py (本节点)
                                     ↓
                /mavros/vision_pose/pose (PoseStamped)
                                     ↓
                     MAVROS → PX4 EKF2 → local_position
"""

import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped


class LidarBridge:
    def __init__(self):
        # 输入：FAST-LIO 里程计话题
        self.odom_topic = rospy.get_param("~odom_topic", "/Odometry")

        # 发布：MAVROS vision_pose（飞控用作定位源）
        self.pose_pub = rospy.Publisher(
            "/mavros/vision_pose/pose", PoseStamped, queue_size=10)

        self.odom_sub = rospy.Subscriber(
            self.odom_topic, Odometry, self._odom_cb, queue_size=10)

        rospy.loginfo("lidar_bridge: 监听 %s → /mavros/vision_pose/pose", self.odom_topic)

    def _odom_cb(self, msg):
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose
        self.pose_pub.publish(pose)


def main():
    rospy.init_node("lidar_bridge")
    LidarBridge()
    rospy.spin()


if __name__ == "__main__":
    main()
