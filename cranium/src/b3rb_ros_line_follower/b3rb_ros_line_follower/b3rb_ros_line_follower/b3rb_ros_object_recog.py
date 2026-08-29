# Copyright 2024-2026 NXP
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import json
import os
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

try:
    from ultralytics import YOLO
except ImportError:
    YOLO = None


class ObjectRecognizer(Node):
    """ROS 2 Node that processes raw compressed camera images using YOLOv8

    to detect traffic sign boards and publish mapping results on `/sign_board_detection`.
    """

    def __init__(self):
        super().__init__('object_recognizer')

        # Camera subscription
        self.subscription_camera = self.create_subscription(
            CompressedImage,
            '/camera/image_raw/compressed',
            self.camera_image_callback,
            10,
        )

        # Detection publisher
        self.publisher_sign = self.create_publisher(
            String, '/sign_board_detection', 10
        )

        # Detection confidence threshold
        self.sign_detection_conf_thresh = 0.5

        # Cooldown / Debounce tracking
        self.last_published_json = None
        self.last_published_time = 0.0
        self.cooldown_duration = 1.0  # seconds

        # Load YOLO model
        self.model = None
        if YOLO is not None:
            dir_path = os.path.dirname(os.path.abspath(__file__))
            src_path = os.path.expanduser(
                '~/cognipilot/cranium/src/b3rb_ros_line_follower/b3rb_ros_line_follower'
            )

            # Prioritize PyTorch (.pt) over ONNX (.onnx) to avoid ONNX Runtime GPU/CPU transfer bugs
            possible_paths = [
                os.path.join(dir_path, 'best.pt'),
                os.path.join(dir_path, 'best.onnx'),
                os.path.join(src_path, 'best.pt'),
                os.path.join(src_path, 'best.onnx'),
                os.path.join(dir_path, 'models', 'best.pt'),
                os.path.join(dir_path, 'models', 'best.onnx'),
            ]

            model_path = next(
                (p for p in possible_paths if os.path.exists(p)), None
            )

            if model_path:
                try:
                    self.model = YOLO(model_path, task='detect')
                    self.get_logger().info(
                        f'Successfully loaded YOLO model: {model_path}'
                    )
                except Exception as e:
                    self.get_logger().error(f'Failed to load YOLO model: {e}')
            else:
                self.get_logger().warn(
                    f'No model found in {dir_path} or {src_path}. Ensure'
                    ' best.pt or best.onnx is present.'
                )
        else:
            self.get_logger().warn(
                'Ultralytics is not installed. Run: pip install ultralytics'
            )

        self.get_logger().info(
            'Object Recognizer Node started. Waiting for compressed camera images...'
        )

    def camera_image_callback(self, message):
        """Decode image and execute YOLO sign detection."""
        np_arr = np.frombuffer(message.data, np.uint8)
        image = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

        if image is None:
            return

        detected_directions_str, debug_image = self.classify_sign(image)

        if detected_directions_str is not None:
            current_time = self.get_clock().now().nanoseconds / 1e9

            # Debouncing: Publish if mapping changes OR cooldown duration elapsed
            if (
                detected_directions_str != self.last_published_json
                or (current_time - self.last_published_time) > self.cooldown_duration
            ):
                msg = String()
                msg.data = detected_directions_str
                self.publisher_sign.publish(msg)
                self.last_published_json = detected_directions_str
                self.last_published_time = current_time
                self.get_logger().info(f'Published Sign Directions: {detected_directions_str}')

    def classify_sign(self, image):
        """Run YOLO inference and perform spatial mapping between letter places and arrow directions."""
        if self.model is None:
            return None, None

        # Direction mapping dictionary initialization (-1 => left, 0 => straight, 1 => right, 7 => not detected)
        detected_directions = {
            "A": 7,
            "B": 7,
            "C": 7,
            "X": 7,
            "Y": 7,
            "Z": 7
        }

        places_identified = []
        temp_place_info = {}
        temp_direction_info = {}
        temp_direction_info_list = []
        debug_image_labelled_data = None

        try:
            # Enforce device='cpu' to prevent ONNX CUDA-to-CPU IOBinding memory errors
            results = self.model(image, device='cpu', stream=True, verbose=False)

            for r in results:
                debug_image_labelled_data = r.plot()

                for box in r.boxes:
                    class_id = int(box.cls[0])
                    label = self.model.names[class_id]
                    conf = float(box.conf[0])

                    if conf > self.sign_detection_conf_thresh:
                        # Use xyxy format [x_min, y_min, x_max, y_max] for accurate spatial alignment
                        coords = box.xyxy.squeeze().tolist()
                        if isinstance(coords, float):
                            continue

                        if label in ["A", "B", "C", "X", "Y", "Z"]:
                            places_identified.append(label)
                            if len(coords) >= 4:
                                # Store exact horizontal center (x_min + x_max) / 2
                                temp_place_info[label] = (coords[0] + coords[2]) / 2.0
                        else:
                            if len(coords) >= 4:
                                x1, x2 = coords[0], coords[2]
                                temp_direction_info[(x1, x2)] = label
                                temp_direction_info_list.append((x1, x2))

            # Spatial mapping logic matching places to directional arrows
            for place in places_identified:
                if place in temp_place_info:
                    place_x_center = temp_place_info[place]
                    temp_identified_tuple = None

                    for start_x, end_x in temp_direction_info_list:
                        if start_x <= place_x_center <= end_x:
                            temp_identified_tuple = (start_x, end_x)
                            break

                    if temp_identified_tuple and temp_identified_tuple in temp_direction_info:
                        label_temp = temp_direction_info[temp_identified_tuple]

                        if label_temp in ["Left", "TURN_LEFT"]:
                            detected_directions[place] = -1
                        elif label_temp in ["Right", "TURN_RIGHT"]:
                            detected_directions[place] = 1
                        elif label_temp in ["Straight", "GO_STRAIGHT"]:
                            detected_directions[place] = 0

            detected_directions_str = json.dumps(detected_directions)
            return detected_directions_str, debug_image_labelled_data

        except Exception as e:
            self.get_logger().error(f'Inference error: {e}')
            return None, None


def main(args=None):
    rclpy.init(args=args)
    node = ObjectRecognizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()