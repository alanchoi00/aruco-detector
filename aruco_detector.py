#!/usr/bin/env python3
"""
aruco_detector.py — simple ArUco detector for the underwater capture.

Subscribes to the ZED left image + camera_info, detects the dock markers, and for
each known ID publishes its pose and range and logs the detection. Independent of
the blue-docking repo: its own cv2.aruco detection, sizes from marker_sizes.yaml.

Publishes (per known marker ID):
    /aruco/<id>/pose    geometry_msgs/PoseStamped   (relative to the camera frame)
    /aruco/<id>/range   std_msgs/Float32            (metres)
And per frame:
    /aruco/detected_ids std_msgs/Int32MultiArray
    /aruco/image_annotated/compressed  (optional, publish_annotated=true)

Run:
    python3 aruco_detector.py --ros-args \
        -p marker_sizes:=marker_sizes.yaml \
        -p aruco_dict:=DICT_ARUCO_ORIGINAL \
        -p image_topic:=/zed/zed_node/left/image_rect_color/compressed \
        -p camera_info_topic:=/zed/zed_node/left/camera_info \
        -p camera_frame:=zed_left_camera_frame
"""

import math

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import Float32, Int32MultiArray

KNOWN_IDS = [201, 202, 301, 302, 303, 304, 305, 401, 402]


def rmat_to_quat(R):
    """Rotation matrix -> (x, y, z, w)."""
    t = np.trace(R)
    if t > 0:
        s = 0.5 / math.sqrt(t + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    else:
        i = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
        if i == 0:
            s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / s
            x = 0.25 * s
            y = (R[0, 1] + R[1, 0]) / s
            z = (R[0, 2] + R[2, 0]) / s
        elif i == 1:
            s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / s
            x = (R[0, 1] + R[1, 0]) / s
            y = 0.25 * s
            z = (R[1, 2] + R[2, 1]) / s
        else:
            s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / s
            x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s
            z = 0.25 * s
    return x, y, z, w


class ArucoDetector(Node):
    def __init__(self):
        super().__init__("aruco_detector")
        gp = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
        self.marker_sizes_path = gp("marker_sizes", "marker_sizes.yaml")
        self.dict_name = gp("aruco_dict", "DICT_ARUCO_ORIGINAL")
        self.image_topic = gp("image_topic", "/zed/zed_node/left/image_rect_color/compressed")
        self.info_topic = gp("camera_info_topic", "/zed/zed_node/left/camera_info")
        self.camera_frame = gp("camera_frame", "zed_left_camera_frame")
        self.publish_annotated = gp("publish_annotated", True)
        self.log_period = float(gp("log_period_s", 1.0))

        with open(self.marker_sizes_path) as f:
            self.size_m = {int(k): float(v)
                           for k, v in yaml.safe_load(f)["marker_size_m"].items()}

        self._dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, self.dict_name))
        try:
            self._detector = cv2.aruco.ArucoDetector(self._dict, cv2.aruco.DetectorParameters())
        except AttributeError:
            self._detector = None

        # one pose + range publisher per known ID
        self.pose_pubs, self.range_pubs = {}, {}
        for mid in KNOWN_IDS:
            self.pose_pubs[mid] = self.create_publisher(PoseStamped, f"/aruco/{mid}/pose", 10)
            self.range_pubs[mid] = self.create_publisher(Float32, f"/aruco/{mid}/range", 10)
        self.ids_pub = self.create_publisher(Int32MultiArray, "/aruco/detected_ids", 10)
        self.annot_pub = (self.create_publisher(CompressedImage, "/aruco/image_annotated/compressed", 5)
                          if self.publish_annotated else None)

        self._K = self._D = None
        self._last_log = {}
        self.create_subscription(CameraInfo, self.info_topic, self._info_cb, 10)
        self.create_subscription(CompressedImage, self.image_topic, self._img_cb, 10)
        self.get_logger().info(
            f"aruco_detector up | dict={self.dict_name} | {len(self.size_m)} sizes | "
            f"watching IDs {KNOWN_IDS}")

    def _info_cb(self, msg: CameraInfo):
        self._K = np.array(msg.k, np.float64).reshape(3, 3)
        self._D = np.array(msg.d, np.float64) if msg.d else np.zeros(5)

    def _img_cb(self, msg: CompressedImage):
        if self._K is None:
            return
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self._dict)

        detected = []
        if ids is not None:
            for c, mid in zip(corners, ids.flatten()):
                mid = int(mid)
                detected.append(mid)
                if mid not in self.pose_pubs:
                    continue
                s = self.size_m.get(mid)
                if s is None:
                    continue
                objp = np.array([[-s / 2, s / 2, 0], [s / 2, s / 2, 0],
                                 [s / 2, -s / 2, 0], [-s / 2, -s / 2, 0]], np.float64)
                ok, rvec, tvec = cv2.solvePnP(objp, c.reshape(4, 2).astype(np.float64),
                                              self._K, self._D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if not ok:
                    continue
                tvec = tvec.flatten()
                rng = float(np.linalg.norm(tvec))
                R, _ = cv2.Rodrigues(rvec)
                qx, qy, qz, qw = rmat_to_quat(R)

                ps = PoseStamped()
                ps.header.stamp = msg.header.stamp
                ps.header.frame_id = self.camera_frame
                ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, tvec)
                ps.pose.orientation.x = qx
                ps.pose.orientation.y = qy
                ps.pose.orientation.z = qz
                ps.pose.orientation.w = qw
                self.pose_pubs[mid].publish(ps)
                self.range_pubs[mid].publish(Float32(data=rng))

                now = self.get_clock().now().nanoseconds * 1e-9
                if now - self._last_log.get(mid, 0.0) >= self.log_period:
                    self._last_log[mid] = now
                    self.get_logger().info(f"marker {mid}: range={rng:.3f} m  "
                                           f"pos=({tvec[0]:.2f},{tvec[1]:.2f},{tvec[2]:.2f})")
                if self.annot_pub is not None:
                    cv2.drawFrameAxes(img, self._K, self._D, rvec, tvec, s * 0.5)

        self.ids_pub.publish(Int32MultiArray(data=detected))
        if self.annot_pub is not None:
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(img, corners, ids)
            ok, buf = cv2.imencode(".jpg", img)
            if ok:
                out = CompressedImage()
                out.header = msg.header
                out.format = "jpeg"
                out.data = buf.tobytes()
                self.annot_pub.publish(out)


def main():
    rclpy.init()
    node = ArucoDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
