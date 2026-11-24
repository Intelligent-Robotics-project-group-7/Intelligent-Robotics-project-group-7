# Person Target API

The Phase 4 tracker exposes the operator-selected person to other ROS 2 nodes. Start the evaluation launch with `phase:=3 tracking:=true`. Run clients inside the same ROS graph as the tracker. The default project container uses ROS domain 84 with localhost discovery, so run the examples from a shell in the running simulation container.

| ROS interface | Type | Purpose |
| --- | --- | --- |
| `/perception/people/tracks` | `std_msgs/msg/String` | Subscribe to a JSON stream of tracks, lock state, and the selected target. |
| `/perception/people/select_target` | `std_msgs/msg/String` | Publish a JSON request with the current `session_id` and a confirmed `track_id`. Send `track_id: null` to clear the selection. |
| `/perception/people/get_target` | `std_srvs/srv/Trigger` | Read one snapshot of the selected target. The request is empty. The call leaves the selection and robot controls unchanged. |

## Select a person and query it

```bash
ros2 topic echo /perception/people/tracks std_msgs/msg/String --once
```

Find a track with `confirmed: true` in the JSON. Substitute its ID and the frame's `session_id` in this example.

```bash
ros2 topic pub --once /perception/people/select_target std_msgs/msg/String \
  '{data: "{\"session_id\":\"YOUR_SESSION_ID\",\"track_id\":1}"}'
ros2 service call /perception/people/get_target std_srvs/srv/Trigger '{}'
```

Wait for `state` to reach `LOCKED` before using the measurement. After `LOST`, select a confirmed track again. Track IDs belong to one tracker session. Use `session_id` together with `track_id` when storing selections.

## Read the response

`success` is `true` when a fresh locked target has a valid position and horizontal bearing in `base_link`. Parse `response.message` as JSON in every case. The service returns `schema_version: 1`, `status`, `state`, `reason`, `session_id`, `selected_id`, and `target`. `stamp_ns` is the source image timestamp in ROS time. `observation_age_s` measures the time since the tracker processed that frame on its monotonic clock. The service rejects observations older than the tracker watchdog's 1.25 s threshold.

| Field in `target` | Meaning |
| --- | --- |
| `track_id` | Session-local ID of the explicitly selected person. |
| `optical_xyz_m` | `[x, y, z]` in the camera optical frame named by `image_frame_id`. Axes point right, down, and forward. |
| `camera_depth_m` | Forward depth along the camera's optical axis. |
| `camera_range_m` | Straight-line distance from the camera origin to the estimated person point. |
| `base_frame_id`, `base_xyz_m` | Frame ID `base_link` and the transformed `[x, y, z]` in metres. Axes point forward, left, and up. TF uses the source image timestamp. |
| `base_ground_range_m` | Horizontal distance from the base origin, `hypot(x, y)`. |
| `turn_yaw_rad`, `turn_yaw_deg` | Horizontal bearing `atan2(y, x)` from the base heading. Positive means left and negative means right. |
| `planar` | Preferred horizontal estimate with `frame_id`, `xy_m`, `ground_range_m`, `turn_yaw_rad`, `turn_yaw_deg`, and `source`. In Pose mode, the source describes the foreground points used. `torso_roi` indicates the torso fallback. |

| `status` | How to interpret `target` |
| --- | --- |
| `ok` | All position and bearing fields are available. |
| `no_observation`, `stale_observation`, `no_locked_target` | `target` is `null`. This covers startup, stale input, and a cleared, occluded, or lost selection. |
| `depth_unavailable` | The 2D lock is still present. Torso position, distance, and bearing fields are `null`. Check `target.planar` separately. |
| `tf_unavailable` | Camera position and distances are available. Base position, horizontal distance, and bearing are `null`. |
| `bearing_undefined` | The transformed torso point has no meaningful horizontal displacement from the base origin. `target.turn_yaw_rad` and `target.turn_yaw_deg` are `null`. Check `target.planar` separately. |

Use the topic for continuous updates. Decode `msg.data` as JSON and read the lock `state` and `target` from that message. For torso geometry, use `target.base_xyz_m` and the matching `target.turn_yaw_rad` or `target.turn_yaw_deg` when the state is `LOCKED` and the fields are present. If messages stop, expire the last observation based on local receipt time. The tracker's input watchdog is 1.25 s. The `tracks` list provides the camera coordinates for visible people when available.

Clients that need horizontal approach geometry can use `target.planar.xy_m` and `target.planar.turn_yaw_deg` when the locked target and `planar` are both present. The existing 3D coordinates, angles, and service `success` continue to describe the torso estimate accepted by the tracker. In Pose mode, a torso point accepted by the depth estimator but below the tracker's 45% support gate is labelled `torso_roi_low_support` and includes `roi_support_fraction`. Pose geometry and this labelled fallback may be available in `target.planar` when the service reports `depth_unavailable`. Consume the snapshot's source timestamp when transforming either estimate.

## Call from Python

```python
import json

import rclpy
from std_srvs.srv import Trigger

rclpy.init()
node = rclpy.create_node('person_target_client')
try:
    client = node.create_client(Trigger, '/perception/people/get_target')
    if not client.wait_for_service(timeout_sec=2.0):
        raise RuntimeError('Person tracker service is unavailable')
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
    if not future.done():
        raise TimeoutError('Person tracker did not respond')
    response = future.result()
    snapshot = json.loads(response.message)
    if response.success:
        target = snapshot['target']
        print(target['base_xyz_m'], target['base_ground_range_m'], target['turn_yaw_deg'])
    else:
        print(snapshot['status'], snapshot['state'])
finally:
    node.destroy_node()
    rclpy.shutdown()
```
