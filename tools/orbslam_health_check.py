#!/usr/bin/env python3

import argparse
import math
import os
import sys
import time

import cv2
import message_filters
import rospy
import rospkg
import tf
from geometry_msgs.msg import PoseStamped
from sensor_msgs import point_cloud2
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from visualization_msgs.msg import Marker


class Audit:
    def __init__(self):
        self.failures = 0
        self.warnings = 0

    def pass_(self, text):
        print("[PASS] " + text)

    def warn(self, text):
        self.warnings += 1
        print("[WARN] " + text)

    def fail(self, text):
        self.failures += 1
        print("[FAIL] " + text)


def read_number(storage, key):
    node = storage.getNode(key)
    if node.empty():
        raise KeyError(key)
    return node.real()


def main():
    parser = argparse.ArgumentParser(description="Audit the Astra S + ORB-SLAM3 ROS runtime.")
    parser.add_argument("--duration", type=float, default=8.0)
    parser.add_argument("--config", default="")
    args = parser.parse_args()

    audit = Audit()
    rospy.init_node("orbslam_health_check", anonymous=True, disable_signals=True)

    if not args.config:
        package_path = rospkg.RosPack().get_path("orb_slam3_ros")
        args.config = os.path.join(package_path, "config", "AstraS_RGBD.yaml")

    counts = {}
    delays = {}
    last = {}
    pair_deltas = []

    def callback(msg, name):
        counts[name] = counts.get(name, 0) + 1
        last[name] = msg
        if hasattr(msg, "header") and msg.header.stamp.to_sec() > 0:
            delays.setdefault(name, []).append(rospy.Time.now().to_sec() - msg.header.stamp.to_sec())

    def pair_callback(rgb, depth):
        counts["pairs"] = counts.get("pairs", 0) + 1
        pair_deltas.append(abs(rgb.header.stamp.to_sec() - depth.header.stamp.to_sec()))

    subscribers = [
        rospy.Subscriber("/camera/rgb/image_raw", Image, callback, callback_args="rgb", queue_size=1),
        rospy.Subscriber("/camera/depth_registered/image_raw", Image, callback, callback_args="depth", queue_size=1),
        rospy.Subscriber("/camera/rgb/camera_info", CameraInfo, callback, callback_args="info", queue_size=1),
        rospy.Subscriber("/orb_slam3/camera_pose", PoseStamped, callback, callback_args="pose", queue_size=1),
        rospy.Subscriber("/orb_slam3/tracking_image", Image, callback, callback_args="tracking", queue_size=1),
        rospy.Subscriber("/orb_slam3/tracked_points", PointCloud2, callback, callback_args="tracked", queue_size=1),
        rospy.Subscriber("/orb_slam3/all_points", PointCloud2, callback, callback_args="all", queue_size=1),
        rospy.Subscriber("/orb_slam3/kf_markers", Marker, callback, callback_args="markers", queue_size=1),
    ]

    rgb_filter = message_filters.Subscriber("/camera/rgb/image_raw", Image, queue_size=1)
    depth_filter = message_filters.Subscriber("/camera/depth_registered/image_raw", Image, queue_size=1)
    synchronizer = message_filters.ApproximateTimeSynchronizer(
        [rgb_filter, depth_filter], queue_size=5, slop=0.1
    )
    synchronizer.registerCallback(pair_callback)

    start = time.monotonic()
    while not rospy.is_shutdown() and time.monotonic() - start < args.duration:
        rospy.sleep(0.02)
    elapsed = time.monotonic() - start

    print("Runtime: ROS_MASTER_URI=%s, sample=%.1fs" %
          (os.environ.get("ROS_MASTER_URI", "<unset>"), elapsed))

    for name in ("rgb", "depth", "pairs", "pose", "tracking", "tracked", "all", "markers"):
        rate = counts.get(name, 0) / elapsed
        if counts.get(name, 0) == 0:
            audit.fail("%s has no messages" % name)
        else:
            audit.pass_("%s rate %.1f Hz" % (name, rate))

    if pair_deltas:
        avg_delta = sum(pair_deltas) / len(pair_deltas)
        if avg_delta <= 0.05:
            audit.pass_("RGB/depth average timestamp delta %.3f s" % avg_delta)
        else:
            audit.warn("RGB/depth average timestamp delta %.3f s" % avg_delta)

    for name in ("pose", "all"):
        values = delays.get(name, [])
        if not values:
            continue
        average = sum(values) / len(values)
        maximum = max(values)
        if average <= 0.5:
            audit.pass_("%s average delay %.3f s, max %.3f s" % (name, average, maximum))
        elif average <= 2.0:
            audit.warn("%s average delay %.3f s, max %.3f s" % (name, average, maximum))
        else:
            audit.fail("%s average delay %.3f s, max %.3f s" % (name, average, maximum))

    rgb = last.get("rgb")
    depth = last.get("depth")
    info = last.get("info")
    cloud = last.get("all")
    marker = last.get("markers")

    storage = cv2.FileStorage(args.config, cv2.FILE_STORAGE_READ)
    if not storage.isOpened():
        audit.fail("cannot open config " + args.config)
    else:
        try:
            expected_width = int(read_number(storage, "Camera.width"))
            expected_height = int(read_number(storage, "Camera.height"))
            expected_fx = read_number(storage, "Camera.fx")
            expected_fy = read_number(storage, "Camera.fy")
            expected_cx = read_number(storage, "Camera.cx")
            expected_cy = read_number(storage, "Camera.cy")
            expected_rgb = int(read_number(storage, "Camera.RGB"))
            depth_factor = read_number(storage, "DepthMapFactor")

            if rgb and (rgb.width, rgb.height) == (expected_width, expected_height):
                audit.pass_("RGB resolution matches config: %dx%d" % (rgb.width, rgb.height))
            elif rgb:
                audit.fail("RGB resolution %dx%d differs from config %dx%d" %
                           (rgb.width, rgb.height, expected_width, expected_height))

            if rgb:
                rgb_encoding_ok = (expected_rgb == 1 and rgb.encoding.lower().startswith("rgb"))
                rgb_encoding_ok = rgb_encoding_ok or (
                    expected_rgb == 0 and rgb.encoding.lower().startswith("bgr")
                )
                if rgb_encoding_ok:
                    audit.pass_("Camera.RGB matches image encoding " + rgb.encoding)
                else:
                    audit.fail("Camera.RGB does not match image encoding " + rgb.encoding)

            if depth:
                if depth.encoding == "32FC1" and abs(depth_factor - 1.0) < 1e-6:
                    audit.pass_("32FC1 depth correctly uses DepthMapFactor=1.0")
                elif depth.encoding == "16UC1" and abs(depth_factor - 1000.0) < 1e-6:
                    audit.pass_("16UC1 depth correctly uses DepthMapFactor=1000.0")
                else:
                    audit.fail("depth encoding %s conflicts with DepthMapFactor=%g" %
                               (depth.encoding, depth_factor))

            if info:
                actual = (info.K[0], info.K[4], info.K[2], info.K[5])
                expected = (expected_fx, expected_fy, expected_cx, expected_cy)
                largest_error = max(abs(a - b) for a, b in zip(actual, expected))
                if largest_error < 1e-3:
                    audit.pass_("camera intrinsics match CameraInfo")
                else:
                    audit.fail("camera intrinsics differ from CameraInfo; max error %.6f" %
                               largest_error)
        except KeyError as error:
            audit.fail("missing config key " + str(error))
        finally:
            storage.release()

    if cloud:
        points = list(point_cloud2.read_points(
            cloud, field_names=("x", "y", "z"), skip_nans=False
        ))
        finite = [p for p in points if all(math.isfinite(value) for value in p)]
        nonzero = [p for p in finite if any(abs(value) > 1e-6 for value in p)]
        if len(nonzero) == cloud.width and nonzero:
            audit.pass_("all_points contains %d finite nonzero points" % len(nonzero))
        else:
            audit.warn("all_points width=%d, finite nonzero=%d" %
                       (cloud.width, len(nonzero)))
        if nonzero:
            z_values = [p[2] for p in nonzero]
            if max(abs(value) for point in nonzero for value in point) > 0.1:
                audit.pass_("map scale is meter-sized; z range %.3f..%.3f m" %
                            (min(z_values), max(z_values)))
            else:
                audit.fail("map coordinates are below 0.1 m; check DepthMapFactor")

    if marker:
        if marker.header.stamp.to_sec() > 0:
            audit.pass_("keyframe marker has a timestamp")
        else:
            audit.warn("keyframe marker timestamp is zero")

    listener = tf.TransformListener()
    try:
        listener.waitForTransform("world", "orb_camera", rospy.Time(0), rospy.Duration(2.0))
        listener.lookupTransform("world", "orb_camera", rospy.Time(0))
        audit.pass_("TF world -> orb_camera is available")
    except Exception as error:
        audit.fail("TF world -> orb_camera unavailable: %s" % error)

    print("Summary: %d failure(s), %d warning(s)" % (audit.failures, audit.warnings))
    return 1 if audit.failures else 0


if __name__ == "__main__":
    sys.exit(main())
