#!/usr/bin/env python3
import rospy
import numpy as np
from collections import deque
from geometry_msgs.msg import Vector3Stamped, Quaternion
from std_msgs.msg import Bool
from apriltag_ros.msg import AprilTagDetectionArray
from module import operation_quaternion as oq

class TagAlignmentController():
    """
    Align the body orientation to the detected AprilTag.
    The relative rotation required in the body frame is sent to GimbalrotorNavigator
    through "body_rot_delta" (rotation vector in body frame). The navigator composes it
    with the current target orientation and checks the roll/pitch limits
    (navigation/body_rot_roll_limit, navigation/body_rot_pitch_limit).
    """
    def __init__(self):
        # ros node
        rospy.init_node("tag_alignment_controller")
        self.body_rot_publisher = rospy.Publisher("/gimbalrotor/body_rot_delta", Vector3Stamped, queue_size=10)
        self.tag_detection_subscriber = rospy.Subscriber("/tag_detections", AprilTagDetectionArray, self.callback_tag_detection)
        # controller switching
        self.controller_switch = rospy.Subscriber("/gimbalrotor/tag_alignment_controller_switch", Bool, self.callback_controller_switch)
        self.is_controller_enabled = False
        # desired pose of detected tag
        self.desired_tag_orientation = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)
        self.q_camera_body = Quaternion(x=0.5, y=-0.5, z=0.5, w=0.5)
        self.gain_rotation = rospy.get_param("~gain_rotation", 0.5)
        # hysteresis of the rotation error [rad]:
        # start correcting when error > start_thresh, stop correcting when error < stop_thresh
        self.start_thresh = rospy.get_param("~start_thresh", 0.05)
        self.stop_thresh = rospy.get_param("~stop_thresh", 0.02)
        self.is_correcting = False
        # alignment is regarded as finished when error < stop_thresh continues for aligned_duration [s],
        # then the controller is disabled automatically
        self.aligned_duration = rospy.get_param("~aligned_duration", 3.0)
        self.aligned_start_time = None
        # max rotation angle of one command [rad]
        self.max_step_angle = rospy.get_param("~max_step_angle", 0.1)
        # interval of publishing the rotation command [s]
        self.publish_interval = rospy.get_param("~publish_interval", 1.0)
        self.last_publish_time = rospy.Time.now().to_sec()
        # detection filter
        # id of the tag to align (-1: use the first detection)
        self.tag_id = rospy.get_param("~tag_id", -1)
        # time window of averaging the rotation error [s]
        self.filter_window = rospy.get_param("~filter_window", 1.5)
        # minimum number of samples in the window to use the filtered error
        self.min_samples = rospy.get_param("~min_samples", 5)
        # samples whose distance from the median exceeds this value are rejected as outliers [rad]
        self.outlier_thresh = rospy.get_param("~outlier_thresh", 0.1)
        # (stamp, rotation vector of the error in camera frame)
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
        samples = np.array([rotvec for _, rotvec in self.error_buffer])
        # reject outliers by the distance from the component-wise median
        median = np.median(samples, axis=0)
        inliers = samples[np.linalg.norm(samples - median, axis=1) < self.outlier_thresh]
        if len(inliers) < self.min_samples:
            return None
        return np.mean(inliers, axis=0)

    def callback_tag_detection(self, msg):
        current_time = rospy.Time.now().to_sec()
        detection = self.select_detection(msg.detections)
        if detection is not None:
            tag_orientation = detection.pose.pose.pose.orientation
            # rotation error expressed in the camera frame
            rotation_camera = oq.synthesize_quaternion(tag_orientation, oq.conjugate(self.desired_tag_orientation))
            # shortest rotation vector (angle in [0, pi])
            self.error_buffer.append((current_time, oq.makeinstance_rotation(rotation_camera).as_rotvec()))

        rotvec_camera = self.filter_error(current_time)
        if rotvec_camera is None:
            return
        angle = np.linalg.norm(rotvec_camera)
        rospy.loginfo_throttle(1.0, "Filtered rotation error in camera frame: x=%.3f, y=%.3f, z=%.3f, angle=%.3f (%d samples)",
                               rotvec_camera[0], rotvec_camera[1], rotvec_camera[2], angle, len(self.error_buffer))
        if not self.is_controller_enabled:
            return

        # hysteresis
        if self.is_correcting and angle < self.stop_thresh:
            self.is_correcting = False
            rospy.loginfo("Rotation error %.3f < stop_thresh %.3f: stop correcting", angle, self.stop_thresh)
        elif not self.is_correcting and angle > self.start_thresh:
            self.is_correcting = True
            rospy.loginfo("Rotation error %.3f > start_thresh %.3f: start correcting", angle, self.start_thresh)

        # finish condition
        if angle < self.stop_thresh:
            if self.aligned_start_time is None:
                self.aligned_start_time = current_time
            elif current_time - self.aligned_start_time > self.aligned_duration:
                rospy.loginfo("Aligned for %.1f s: tag alignment finished, controller is disabled", self.aligned_duration)
                self.set_controller_enabled(False)
                return
        else:
            self.aligned_start_time = None

        if not self.is_correcting:
            return

        if current_time - self.last_publish_time > self.publish_interval:
            self.publish_body_rot_delta(rotvec_camera)
            self.last_publish_time = current_time
            # the body rotates after the command: discard the samples measured before it
            self.error_buffer.clear()

    def callback_controller_switch(self, msg):
        self.set_controller_enabled(msg.data)

    def set_controller_enabled(self, enabled):
        if enabled:
            rospy.loginfo("Tag alignment controller is enabled")
        else:
            rospy.loginfo("Tag alignment controller is disabled")
        self.is_controller_enabled = enabled
        # reset the internal states
        self.is_correcting = False
        self.aligned_start_time = None
        self.error_buffer.clear()

    def publish_body_rot_delta(self, rotvec_camera):
        # express the rotation vector in camera frame in body frame
        # (equivalent to q_camera_body^-1 * q * q_camera_body for the quaternion)
        rotvec_body = self.gain_rotation * oq.makeinstance_rotation(self.q_camera_body).inv().apply(rotvec_camera)
        # saturate the rotation angle of one command
        step_angle = np.linalg.norm(rotvec_body)
        if step_angle > self.max_step_angle:
            rotvec_body *= self.max_step_angle / step_angle
        rospy.loginfo("Body rotation command (rotvec): x=%.3f, y=%.3f, z=%.3f",
                      rotvec_body[0], rotvec_body[1], rotvec_body[2])
        msg = Vector3Stamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "body"
        msg.vector.x = rotvec_body[0]
        msg.vector.y = rotvec_body[1]
        msg.vector.z = rotvec_body[2]
        self.body_rot_publisher.publish(msg)

if __name__ == '__main__':
    controller = TagAlignmentController()
    rospy.spin()
