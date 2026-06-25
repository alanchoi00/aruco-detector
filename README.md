# aruco-detector

A simple, standalone ROS 2 node that detects the dock ArUco markers during an
underwater capture and publishes a pose + range per marker. It is independent of any
docking/control code: it runs its own `cv2.aruco` detection and reads marker sizes
from a YAML file.

It is meant to run **alongside** your existing rosbag recording (kept elsewhere) so you
get live per-marker feedback and topics during the capture, without changing how you
record.

## What it publishes

Per known marker ID (`201, 202, 301-305, 401, 402`):

| Topic | Type | Meaning |
|---|---|---|
| `/aruco/<id>/pose` | `geometry_msgs/PoseStamped` | marker pose in the camera frame |
| `/aruco/<id>/range` | `std_msgs/Float32` | distance to marker (m) |

Per frame:

| Topic | Type | Meaning |
|---|---|---|
| `/aruco/detected_ids` | `std_msgs/Int32MultiArray` | IDs seen this frame |
| `/aruco/image_annotated/compressed` | `sensor_msgs/CompressedImage` | markers + axes drawn (toggle with `publish_annotated`) |

Detections are also logged (throttled to once per second per marker):
`marker 201: range=1.234 m pos=(x,y,z)`.

## Dependencies

- Python: `numpy`, `opencv-contrib-python`, `pyyaml` (`pip install -r requirements.txt`)
- ROS 2: `rclpy`, `sensor_msgs`, `geometry_msgs`, `std_msgs` (from your ROS 2 install)

## Config

`config/marker_sizes.yaml` maps each ID to its **black-square** side length in metres
(this is what `solvePnP` uses; it is not the total print size):

```yaml
dictionary: DICT_ARUCO_ORIGINAL
marker_size_m:
  201: 0.15564
  202: 0.15564
  301: 0.07782
  302: 0.04669
  303: 0.04669
  304: 0.04669
  305: 0.04669
  401: 0.03696
  402: 0.03696
```

## Usage with rosbag during an underwater capture

The detector does not record; it consumes the camera topics live. Run it in parallel
with your existing rosbag script so the bag captures raw sensor data **and** the
`/aruco/*` topics for later review.

**1. Start the camera** (ZED driver, etc.) so the image + camera_info topics publish.

**2. Start the detector:**

```bash
python3 aruco_detector.py --ros-args \
  -p marker_sizes:=config/marker_sizes.yaml \
  -p aruco_dict:=DICT_ARUCO_ORIGINAL \
  -p image_topic:=/zed/zed_node/left/image_rect_color/compressed \
  -p camera_info_topic:=/zed/zed_node/left/camera_info \
  -p camera_frame:=zed_left_camera_frame
```

**3. Start your rosbag script** (kept in your other repo). To capture the detector
output for offline review, add the `/aruco/*` topics to that script's topic list, e.g.:

```
/aruco/detected_ids
/aruco/201/pose
/aruco/201/range
... (one /pose and /range per ID)
/aruco/image_annotated/compressed   # optional; large
```

**4. During the dive**, watch the logs (`marker <id>: range=…`) or
`/aruco/image_annotated/compressed` (e.g. in Foxglove/rqt) to confirm markers are
being detected and to gauge usable range live.

**5. Stop** the rosbag, then the detector. The bag now holds the raw capture; the
`/aruco/*` topics are a live cross-check.

> The published range is a **cross-check**, not ground truth. Underwater it is biased by
> port refraction and degrades with distance; use a tape/surveyed range as ground truth.
> The range is only correct if `marker_sizes.yaml` matches the printed markers.

## Notes

- `publish_annotated:=false` disables the annotated image (saves bandwidth/space).
- `log_period_s` controls per-marker log rate (default 1.0 s).
- If your camera publishes raw (not compressed) images, change `image_topic` and adapt
  the subscription type accordingly.
