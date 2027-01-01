"""ROS 2 adapter for osr-rover-code. Untested: needs ROS 2, the camera driver and the rover.

Run the OSR with enable_odometry and publish_transform on. Replace /odom with a fused estimate
(wheel odometry, IMU and visual odometry) before relying on it beyond a few metres.
"""
from __future__ import annotations

import sys

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .camera import Camera
from .detect import OnnxObbDetector
from .learn import SampleLog
from .mission import Mission
from .types import GraspResult


class VisionNode(Node):
    def __init__(self):
        super().__init__("rover_vision")
        for name, default in (("model", "models/butts.onnx"), ("area", [0.0, -1.0, 6.0, -1.0, 6.0, 1.0, 0.0, 1.0]),
                              ("samples", "samples")):
            self.declare_parameter(name, default)
        get = lambda n: self.get_parameter(n).value
        self.mission = Mission(Camera.mast(), OnnxObbDetector(get("model")), np.reshape(get("area"), (-1, 2)),
                               log=SampleLog(get("samples")))
        self.bridge, self.pose, self.busy = CvBridge(), None, False
        self.drive = self.create_publisher(Twist, "/cmd_vel", 1)
        self.target = self.create_publisher(String, "/garbage/grasp_target", 1)
        self.create_subscription(String, "/garbage/grasp_result", self.on_result, 1)
        self.create_subscription(Odometry, "/odom", self.on_odom, 5)
        rgb, depth = Subscriber(self, Image, "/mast/rgb"), Subscriber(self, Image, "/mast/depth")
        self.sync = ApproximateTimeSynchronizer([rgb, depth], 2, 0.03)
        self.sync.registerCallback(self.on_frame)
        self.last_frame = self.get_clock().now()
        self.create_timer(0.2, self.watchdog)

    def on_odom(self, m):
        q, p = m.pose.pose.orientation, m.pose.pose.position
        self.pose = np.array([p.x, p.y, 2 * np.arctan2(q.z, q.w)])

    def on_frame(self, rgb, depth):
        if self.pose is None:
            return
        self.last_frame = self.get_clock().now()
        z = self.bridge.imgmsg_to_cv2(depth, "passthrough")
        z = z / 1000.0 if z.dtype == np.uint16 else z
        step = self.mission.step(self.bridge.imgmsg_to_cv2(rgb, "bgr8"), z, self.pose,
                                 rgb.header.stamp.sec + rgb.header.stamp.nanosec * 1e-9)
        m = Twist()
        # The OSR turns on the spot only for angular.y with zero linear.x, and positive is clockwise
        # (see calculate_rotate_in_place_cmd: left wheels forward, right wheels backward).
        m.linear.x, m.angular.z, m.angular.y = step.command.v, step.command.w, -step.command.spin
        self.drive.publish(m)
        if step.grasp:
            self.target.publish(String(data=step.grasp.to_json()))

    def on_result(self, m):
        self.mission.on_grasp_result(GraspResult.from_json(m.data))

    def watchdog(self):
        if (self.get_clock().now() - self.last_frame).nanoseconds > 1e9:
            self.drive.publish(Twist())


def main():
    rclpy.init(args=sys.argv)
    rclpy.spin(VisionNode())


if __name__ == "__main__":
    main()
