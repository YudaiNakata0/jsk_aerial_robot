#!/usr/bin/env python3
import rospy
import numpy as np
from collections import deque
from geometry_msgs.msg import Vector3, Quaternion
from std_msgs.msg import Bool
from apriltag_ros.msg import AprilTagDetectionArray
from module import operation_quaternion as oq

class TagPositionAlignmentController():
    """
    Align the body position to the detected AprilTag.
    The tag position in the camera frame is controlled to the desired position.
    The required translation in the body frame is sent to body_frame_pos_nav.py
    through "body_frame_pos_offset" (position offset in body frame [m]).
    body_frame_pos_nav.py converts it to the world frame and sends POS_MODE to uav/nav.
    """
    def __init__(self):
        # ros node
        rospy.init_node("tag_position_alignment_controller")
        self.offset_publisher = rospy.Publisher("/gimbalrotor/body_frame_pos_offset", Vector3, queue_size=10)
        self.tag_detection_subscriber = rospy.Subscriber("/tag_detections", AprilTagDetectionArray, self.callback_tag_detection)
        # controller switching
        self.controller_switch = rospy.Subscriber("/gimbalrotor/tag_position_alignment_controller_switch", Bool, self.callback_controller_switch)
        self.is_controller_enabled = False
        # desired position of detected tag in camera frame [m] (x: right, y: down, z: optical axis)
        self.desired_tag_position = np.array(rospy.get_param("~desired_position", [0.0, 0.0, 0.5]), dtype=float)
        # axes to control in body frame (x, y, z), 0: disabled, 1: enabled
        self.axis_mask = np.array(rospy.get_param("~axis_mask", [1, 1, 1]), dtype=float)
        self.q_camera_body = Quaternion(x=0.5, y=-0.5, z=0.5, w=0.5)
        self.gain_position = rospy.get_param("~gain_position", 0.5)
        # hysteresis of the position error [m]:
        # start correcting when error > start_thresh, stop correcting when error < stop_thresh
        self.start_thresh = rospy.get_param("~start_thresh", 0.03)
        self.stop_thresh = rospy.get_param("~stop_thresh", 0.01)
        self.is_correcting = False
        # alignment is regarded as finished when error < stop_thresh continues for aligned_duration [s],
        # then the controller is disabled automatically
        self.aligned_duration = rospy.get_param("~aligned_duration", 3.0)
        self.aligned_start_time = None
        # max translation of one command [m] (must be smaller than ~max_offset of body_frame_pos_nav.py)
        self.max_step = rospy.get_param("~max_step", 0.1)
        # interval of publishing the translation command [s]
        self.publish_interval = rospy.get_param("~publish_interval", 1.0)
        self.last_publish_time = rospy.Time.now().to_sec()
        # detection filter
        # id of the tag to align (-1: use the first detection)
        self.tag_id = rospy.get_param("~tag_id", -1)
        # time window of averaging the position error [s]
        self.filter_window = rospy.get_param("~filter_window", 1.5)
        # minimum number of samples in the window to use the filtered error
        self.min_samples = rospy.get_param("~min_samples", 5)
        # samples whose distance from the median exceeds this value are rejected as outliers [m]
        self.outlier_thresh = rospy.get_param("~outlier_thresh", 0.05)
        # (stamp, position error in camera frame)
        self.error_buffer = deque()

    def select_detection(self, detections):
        if self.tag_id < 0:
            return detections[0] if len(detections) > 0 else None
        for detection in detections:
            if self.tag_id in detection.id:
                return detection
        return None

    def filter_error(self, current_time):
        # drop old samples
        while len(self.error_buffer) > 0 and current_time - self.error_buffer[0][0] > self.filter_window:
            self.error_buffer.popleft()
        if len(self.error_buffer) < self.min_samples:
            return None
        samples = np.array([error for _, error in self.error_buffer])
        # reject outliers by the distance from the component-wise median
        median = np.median(samples, axis=0)
        inliers = samples[np.linalg.norm(samples - median, axis=1) < self.outlier_thresh]
        if len(inliers) < self.min_samples:
            return None
        return np.mean(inliers, axis=0)

    def camera_to_body(self, vec_camera):
        # express the vector in camera frame in body frame
        return oq.makeinstance_rotation(self.q_camera_body).inv().apply(vec_camera)

    def callback_tag_detection(self, msg):
        current_time = rospy.Time.now().to_sec()
        detection = self.select_detection(msg.detections)
        if detection is not None:
            p = detection.pose.pose.pose.position
            # position error expressed in the camera frame
            # (the body has to move by this vector so that the tag comes to the desired position)
            error_camera = np.array([p.x, p.y, p.z]) - self.desired_tag_position
            self.error_buffer.append((current_time, error_camera))

        error_camera = self.filter_error(current_time)
        if error_camera is None:
            return
        error_body = self.axis_mask * self.camera_to_body(error_camera)
        distance = np.linalg.norm(error_body)
        rospy.loginfo_throttle(1.0, "Filtered position error in body frame: x=%.3f, y=%.3f, z=%.3f, norm=%.3f (%d samples)",
                               error_body[0], error_body[1], error_body[2], distance, len(self.error_buffer))
        if not self.is_controller_enabled:
            return

        # hysteresis
        if self.is_correcting and distance < self.stop_thresh:
            self.is_correcting = False
            rospy.loginfo("Position error %.3f < stop_thresh %.3f: stop correcting", distance, self.stop_thresh)
        elif not self.is_correcting and distance > self.start_thresh:
            self.is_correcting = True
            rospy.loginfo("Position error %.3f > start_thresh %.3f: start correcting", distance, self.start_thresh)

        # finish condition
        if distance < self.stop_thresh:
            if self.aligned_start_time is None:
                self.aligned_start_time = current_time
            elif current_time - self.aligned_start_time > self.aligned_duration:
                rospy.loginfo("Aligned for %.1f s: tag position alignment finished, controller is disabled", self.aligned_duration)
                self.set_controller_enabled(False)
                return
        else:
            self.aligned_start_time = None

        if not self.is_correcting:
            return

        if current_time - self.last_publish_time > self.publish_interval:
            self.publish_body_pos_offset(error_body)
            self.last_publish_time = current_time
            # the body moves after the command: discard the samples measured before it
            self.error_buffer.clear()

    def callback_controller_switch(self, msg):
        self.set_controller_enabled(msg.data)

    def set_controller_enabled(self, enabled):
        if enabled:
            rospy.loginfo("Tag position alignment controller is enabled")
        else:
            rospy.loginfo("Tag position alignment controller is disabled")
        self.is_controller_enabled = enabled
        # reset the internal states
        self.is_correcting = False
        self.aligned_start_time = None
        self.error_buffer.clear()

    def publish_body_pos_offset(self, error_body):
        offset_body = self.gain_position * error_body
        # saturate the translation of one command
        step = np.linalg.norm(offset_body)
        if step > self.max_step:
            offset_body *= self.max_step / step
        rospy.loginfo("Body translation command: x=%.3f, y=%.3f, z=%.3f",
                      offset_body[0], offset_body[1], offset_body[2])
        msg = Vector3()
        msg.x = offset_body[0]
        msg.y = offset_body[1]
        msg.z = offset_body[2]
        self.offset_publisher.publish(msg)

if __name__ == '__main__':
    controller = TagPositionAlignmentController()
    rospy.spin()
