# NXP_CUP 2026

ROS 2 computer vision package for an autonomous buggy (NXP B3RB platform). It provides three independent perception nodes that process the robot's camera feed to support lane following, sign-based navigation, and QR code checkpoint detection.

## Nodes

### 1. `edge_vectors_publisher`
Detects the left and right lane/track boundaries from the camera image using classical image processing (grayscale thresholding + contour analysis) and publishes them as directional vectors for a downstream steering/control node.

- **Subscribes:** `/camera/image_raw/compressed` (`sensor_msgs/CompressedImage`)
- **Publishes:**
  - `/edge_vectors` (`synapse_msgs/EdgeVectors`) — detected left/right boundary vectors
  - `/debug_images/thresh_image` (`sensor_msgs/CompressedImage`) — binary threshold debug view
  - `/debug_images/vector_image` (`sensor_msgs/CompressedImage`) — detected vectors overlaid on the frame

### 2. `object_recognizer`
Runs a YOLOv8 model to detect signage in the environment (place letters `A`–`Z` paired with directional arrows), spatially matches each letter to its associated arrow, and publishes a direction mapping.

- **Subscribes:** `/camera/image_raw/compressed` (`sensor_msgs/CompressedImage`)
- **Publishes:** `/sign_board_detection` (`std_msgs/String`) — JSON mapping of place letters to directions (`-1` = left, `0` = straight, `1` = right, `7` = not detected)
- **Requires:** a trained YOLO weights file (`best.pt` or `best.onnx`) placed alongside the node or in `~/cognipilot/cranium/src/b3rb_ros_line_follower/b3rb_ros_line_follower`

### 3. `b3rb_ros_qr_detection`
Detects and decodes QR codes in view using `pyzbar` (primary) with an OpenCV adaptive-threshold fallback, then applies frame-stability debouncing before publishing a confirmed reading.

- **Subscribes:**
  - `/camera/image_raw` (`sensor_msgs/Image`)
  - `/camera/image_raw/compressed` (`sensor_msgs/CompressedImage`)
- **Publishes:**
  - `/qr_detection` (`std_msgs/String`) — decoded QR text
  - `/debug_images/qr_code` (`sensor_msgs/CompressedImage`) — annotated debug view

## Requirements

- ROS 2 (tested with `rclpy`)
- Python 3
- OpenCV (`opencv-python`)
- NumPy
- `ultralytics` (for YOLO-based sign detection)
- `pyzbar` (recommended, for robust QR detection)
- `synapse_msgs` (custom message package providing `EdgeVectors`)

Install Python dependencies:
```bash
pip install opencv-python numpy ultralytics pyzbar
```

## Building

From your ROS 2 workspace root:
```bash
colcon build --packages-select b3rb_ros_line_follower
source install/setup.bash
```

## Running

Each node can be run individually:
```bash
ros2 run b3rb_ros_line_follower edge_vectors_publisher
ros2 run b3rb_ros_line_follower object_recognizer
ros2 run b3rb_ros_line_follower b3rb_ros_qr_detection
```

Debug image topics can be viewed in tools such as `rqt_image_view` or Foxglove Studio.

## Notes

- The sign-detection node expects a trained model file (`best.pt`/`best.onnx`) — it will log a warning and continue running without detections if none is found.
- QR detection uses a configurable stability window (`stability_frames`, default 3) and minimum area (`qr_area_min`, default 100) via ROS parameters.

## License

Licensed under the Apache License, Version 2.0. See individual source files for full copyright headers.
