#!/usr/bin/env python3

# Copyright 2024-2026 NXP
# Licensed under the Apache License, Version 2.0

import rclpy
from rclpy.node import Node
import cv2
import numpy as np

from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import String

# Attempt to import pyzbar for superior QR robustness
try:
    from pyzbar.pyzbar import decode
    HAS_PYZBAR = True
except ImportError:
    HAS_PYZBAR = False
    decode = None

QOS_PROFILE_DEFAULT = 10

class QRDetectionNode(Node):
    """
    Robust QR Detection Node for NXP B3RB.
    Uses PyZbar as primary. Safe OpenCV fallback that ignores ECI warnings.
    Includes adaptive thresholding and frame-stability debouncing.
    """
    def __init__(self):
        super().__init__('b3rb_ros_qr_detection')

        self.declare_parameter('stability_frames', 3)
        self.declare_parameter('qr_area_min', 100)          # CHANGED to 100 to guarantee small QRs like HOS_X are detected
        self.declare_parameter('use_compressed', False)

        self.stability_threshold = self.get_parameter('stability_frames').value
        self.qr_area_min = self.get_parameter('qr_area_min').value
        self.use_compressed = self.get_parameter('use_compressed').value

        if not HAS_PYZBAR:
            self.get_logger().warn("PyZbar not installed! Install 'pip install pyzbar' for best robustness.")

        self.subscription_camera = self.create_subscription(
            Image, '/camera/image_raw', self.camera_callback, QOS_PROFILE_DEFAULT)
        self.subscription_camera_compressed = self.create_subscription(
            CompressedImage, '/camera/image_raw/compressed', self.compressed_callback, QOS_PROFILE_DEFAULT)

        self.publisher_qr = self.create_publisher(String, '/qr_detection', QOS_PROFILE_DEFAULT)
        self.publisher_debug = self.create_publisher(CompressedImage, '/debug_images/qr_code', QOS_PROFILE_DEFAULT)

        self.qr_detector = cv2.QRCodeDetector()
        self.last_detected_text = ""
        self.stable_text = ""
        self.consecutive_hits = 0
        self.cooldown_frames = 0

        self.get_logger().info("Ultra-Robust B3RB QR Detection Node Initialized.")

    def _detect_qr_codes(self, cv_image):
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        detected_objects = []

        # 1. Primary Detector: PyZbar
        if HAS_PYZBAR:
            try:
                decoded = decode(gray)
                for obj in decoded:
                    try:
                        text = obj.data.decode("utf-8").strip().upper()
                    except:
                        text = str(obj.data).strip().upper()
                    points = np.array([(p.x, p.y) for p in obj.polygon], dtype=np.int32)
                    detected_objects.append({'data': text, 'points': points})
            except Exception as e:
                self.get_logger().debug(f"PyZbar detection failed: {str(e)}")

        # 2. Safe OpenCV Fallback (Only runs if PyZbar missed it)
        if not detected_objects:
            try:
                thresh = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
                                               cv2.THRESH_BINARY, 11, 2)
                data, points, _ = self.qr_detector.detectAndDecode(thresh)
                if data:
                    data = data.strip().upper()
                    if len(points) > 0 and points.ndim >= 2:
                        detected_objects.append({'data': data, 'points': points.astype(np.int32)})
            except Exception as e:
                # This silence's OpenCV's annoying "ECI is not supported" warning gracefully.
                if "ECI" not in str(e):
                    self.get_logger().debug(f"OpenCV fallback error: {str(e)}")

        return detected_objects

    def process_frame(self, cv_image):
        if cv_image is None or cv_image.size == 0:
            return

        detected_objects = self._detect_qr_codes(cv_image)
        
        current_text = ""
        best_points = None
        if detected_objects:
            # If multiple QRs in view, pick the largest one (closest to robot)
            largest_area = 0
            for obj in detected_objects:
                if obj['points'] is not None and len(obj['points']) >= 4:
                    area = cv2.contourArea(obj['points'])
                    if area > largest_area and area > self.qr_area_min:
                        largest_area = area
                        current_text = obj['data']
                        best_points = obj['points']

        # ----- Strict Debouncing Algorithm -----
        if self.cooldown_frames > 0:
            self.cooldown_frames -= 1

        if current_text:
            if current_text == self.last_detected_text:
                self.consecutive_hits += 1
                if self.consecutive_hits >= self.stability_threshold and self.cooldown_frames == 0:
                    if current_text != self.stable_text:
                        self.stable_text = current_text
                        self.publish_qr(current_text, cv_image, best_points)
                        self.cooldown_frames = 10
                        self.get_logger().info(f"🔑 QR Code Scanned & Published: '{current_text}'")
            else:
                self.consecutive_hits = 0
                self.last_detected_text = current_text
        else:
            self.consecutive_hits = 0
            self.last_detected_text = ""

    def publish_qr(self, qr_text, cv_image, points):
        qr_msg = String()
        qr_msg.data = qr_text
        self.publisher_qr.publish(qr_msg)

        if points is not None and len(points) >= 4:
            try:
                cv2.polylines(cv_image, [points], True, (0, 255, 0), 3)
                cv2.putText(cv_image, qr_text, (points[0][0], max(20, points[0][1] - 10)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            except Exception as e:
                self.get_logger().debug(f"Debug drawing error: {str(e)}")

        _, encoded_data = cv2.imencode('.jpg', cv_image)
        debug_msg = CompressedImage()
        debug_msg.format = "jpeg"
        debug_msg.data = encoded_data.tobytes()
        self.publisher_debug.publish(debug_msg)

    def camera_callback(self, msg: Image):
        if self.use_compressed:
            return
        try:
            cv_image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
            if msg.encoding in ['rgb8', 'RGB8']:
                cv_image = cv2.cvtColor(cv_image, cv2.COLOR_RGB2BGR)
            self.process_frame(cv_image)
        except Exception as e:
            self.get_logger().error(f"Image conversion error: {str(e)}")

    def compressed_callback(self, msg: CompressedImage):
        if not self.use_compressed:
            return
        try:
            np_arr = np.frombuffer(msg.data, np.uint8)
            cv_image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            self.process_frame(cv_image)
        except Exception as e:
            self.get_logger().error(f"Compressed conversion error: {str(e)}")


def main(args=None):
    rclpy.init(args=args)
    node = QRDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()