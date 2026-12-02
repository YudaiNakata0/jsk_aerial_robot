#!/usr/bin/env python3
"""
Relative position navigation along the body frame.

Subscribe:
  /<robot_ns>/body_frame_pos_offset (geometry_msgs/Vector3)
      position offset [m] expressed in the body frame
  /<robot_ns>/uav/cog/odom (nav_msgs/Odometry)           current CoG position
  /<robot_ns>/uav/<orientation_frame>/odom (nav_msgs/Odometry)  body orientation
  /<robot_ns>/debug/pose/pid (aerial_robot_msgs/PoseControlPid) current target position

Publish:
  /<robot_ns>/uav/nav (aerial_robot_msgs/FlightNav)
      world frame POS_MODE for xyz (navigator only accepts it in HOVER state)

Params:
  ~robot_ns          (str,   default "gimbalrotor")
  ~orientation_frame (str,   default "baselink")  "baselink" or "cog"
  ~rotation          (str,   default "full")      "full": roll/pitch/yaw, "yaw": yaw only (z stays vertical)
  ~base              (str,   default "target")    "target": offset from current target pos,
                                                  "current": offset from current estimated pos
  ~max_offset        (float, default 0.3)         reject offsets whose norm exceeds this [m]

Example:
  rostopic pub -1 /gimbalrotor/body_frame_pos_offset geometry_msgs/Vector3 "{x: 0.1, y: 0.0, z: 0.0}"
"""

import numpy as np
import rospy
import tf.transformations as tft
from aerial_robot_msgs.msg import FlightNav, PoseControlPid
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry


class BodyFramePosNav:
    def __init__(self):
        self.robot_ns = rospy.get_param("~robot_ns", "gimbalrotor")
        self.orientation_frame = rospy.get_param("~orientation_frame", "baselink")
        self.rotation = rospy.get_param("~rotation", "full")
        self.base = rospy.get_param("~base", "target")
        self.max_offset = rospy.get_param("~max_offset", 0.3)

        self.cog_pos = None        # np.array(3)
        self.body_quat = None      # [x, y, z, w]
        self.target_pos = None     # np.array(3), from controller debug
        self.target_recv_time = rospy.Time(0)
        self.last_cmd_target = None
        self.last_cmd_time = rospy.Time(0)

        ns = "/" + self.robot_ns
        self.nav_pub = rospy.Publisher(ns + "/uav/nav", FlightNav, queue_size=1)
        rospy.Subscriber(ns + "/uav/cog/odom", Odometry, self.cogOdomCallback, queue_size=1)
        rospy.Subscriber(ns + "/uav/" + self.orientation_frame + "/odom", Odometry,
                         self.orientationOdomCallback, queue_size=1)
        rospy.Subscriber(ns + "/debug/pose/pid", PoseControlPid, self.pidCallback, queue_size=1)
        rospy.Subscriber(ns + "/body_frame_pos_offset", Vector3, self.offsetCallback, queue_size=1)

        rospy.loginfo("[body_frame_pos_nav] ready: publish offset to %s/body_frame_pos_offset "
                      "(rotation: %s, base: %s)", ns, self.rotation, self.base)

    def cogOdomCallback(self, msg):
        p = msg.pose.pose.position
        self.cog_pos = np.array([p.x, p.y, p.z])

    def orientationOdomCallback(self, msg):
        o = msg.pose.pose.orientation
        self.body_quat = [o.x, o.y, o.z, o.w]

    def pidCallback(self, msg):
        self.target_pos = np.array([msg.x.target_p, msg.y.target_p, msg.z.target_p])
        self.target_recv_time = rospy.Time.now()

    def bodyToWorldRotation(self):
        if self.rotation == "yaw":
            _, _, yaw = tft.euler_from_quaternion(self.body_quat)
            return tft.euler_matrix(0, 0, yaw)[:3, :3]
        return tft.quaternion_matrix(self.body_quat)[:3, :3]

    def basePosition(self):
        if self.base == "target" and self.target_pos is not None:
            # if the controller has not reflected the last command yet, chain from the last command
            if (self.last_cmd_target is not None and
                    self.target_recv_time < self.last_cmd_time + rospy.Duration(0.2)):
                return self.last_cmd_target
            return self.target_pos
        if self.base == "target":
            rospy.logwarn_throttle(5.0, "[body_frame_pos_nav] no target pos from debug/pose/pid, use current pos")
        return self.cog_pos

    def offsetCallback(self, msg):
        if self.cog_pos is None or self.body_quat is None:
            rospy.logwarn("[body_frame_pos_nav] odometry is not received yet, ignore offset")
            return

        offset_body = np.array([msg.x, msg.y, msg.z])
        if np.linalg.norm(offset_body) > self.max_offset:
            rospy.logwarn("[body_frame_pos_nav] offset norm %.3f exceeds max_offset %.3f, ignore",
                          np.linalg.norm(offset_body), self.max_offset)
            return

        base_pos = self.basePosition()
        offset_world = self.bodyToWorldRotation().dot(offset_body)
        target = base_pos + offset_world

        nav = FlightNav()
        nav.header.stamp = rospy.Time.now()
        nav.control_frame = FlightNav.WORLD_FRAME
        nav.target = FlightNav.COG
        nav.pos_xy_nav_mode = FlightNav.POS_MODE
        nav.target_pos_x = target[0]
        nav.target_pos_y = target[1]
        nav.pos_z_nav_mode = FlightNav.POS_MODE
        nav.target_pos_z = target[2]
        self.nav_pub.publish(nav)

        self.last_cmd_target = target
        self.last_cmd_time = rospy.Time.now()

        rospy.loginfo("[body_frame_pos_nav] body offset [%.3f, %.3f, %.3f] -> world offset [%.3f, %.3f, %.3f], "
                      "target [%.3f, %.3f, %.3f]",
                      offset_body[0], offset_body[1], offset_body[2],
                      offset_world[0], offset_world[1], offset_world[2],
                      target[0], target[1], target[2])


if __name__ == "__main__":
    rospy.init_node("body_frame_pos_nav")
    BodyFramePosNav()
    rospy.spin()
