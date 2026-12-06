# Pengro Mini-RViz

A React + Vite 2D dashboard for monitoring Pengro through ROS 2. The canvas supports a sensor-frame LiDAR view before SLAM is available and the actual occupancy grid, TF-transformed scan returns, navigation layers, and separately stored annotations when a real map is being published.

## Run locally

```sh
npm install
npm run dev
```

The app connects to `ws://localhost:9090` by default. Change the bridge URL from **Settings**. When the ROS bridge is disconnected, the frontend automatically switches to a clearly labeled, browser-only interactive demo with sample floorplans, simulated scans and robot motion, simulated camera previews, perception summaries, and safe checkpoint navigation. Demo maps, checkpoints, and workflows use separate local-storage keys and are never published to ROS or sent to physical robot controls. When the bridge connects, only live ROS data is shown.

The demo includes Restaurant, Office, and Warehouse floorplans. Mapping follows a collision-aware simulated route, navigation computes a grid path around occupied cells, and the Workflow Builder opens with an editable sample route. Workflow execution remains unavailable because the app has no configured Nav2 action client.

When connected to ROS, clicking **Start Mapping** asks the local Vite backend to detect existing ROS
nodes, start only missing YDLIDAR X2 and Gemini 2 drivers, start the configured
fusion launch when no mapping stack is already present, and wait for live sensor
messages and SLAM readiness before resetting the map. Processes started by the
backend are detached from the Vite terminal and log under
`~/.local/state/pengro-mini-rviz/mapping/`. Keep rosbridge available at the URL
configured in **Settings** so the UI can invoke mapping services.

## ROS 2 topics

The subscriptions are defined in `src/ros/RosTopics.js`:

| Topic | ROS 2 message type | Use |
| --- | --- | --- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Occupancy map |
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR points |
| `/odom` | `nav_msgs/msg/Odometry` | Odom-frame pose and velocity |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | Frame transforms |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Map localization |
| `/plan` | `nav_msgs/msg/Path` | Planned route |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | Navigation goal |
| `/pengro/semantic_map` | `std_msgs/msg/String` | Map-frame table geometry and IDs sent to perception |
| `/pengro/perception/status` | `pengro_perception_msgs/msg/PerceptionStatus` | Orbbec RGB/depth and detector readiness |
| `/pengro/perception/table_occupancy` | `pengro_perception_msgs/msg/TableOccupancyArray` | Confidence-scored table occupancy |
| `/pengro/perception/tracked_people` | `pengro_perception_msgs/msg/TrackedPersonArray` | Tracked customer poses and table associations |
| `/pengro/table_command` | `std_msgs/msg/String` | Command request to the ROS table-check node |
| `/pengro/table_command/result` | `std_msgs/msg/String` | Command result from the ROS table-check node |

The existing `/scan` subscription projects finite, in-range measurements directly into the sensor frame for the centered 2D view. It reports the live scan count, rate, frame ID, and configured range. When a real occupancy grid and current TF are available, the same scan is transformed into the map frame and overlaid on the actual map. Map-frame robot poses, paths, and goals are also shown only when supplied or resolvable through real ROS transforms.

The frontend creates one `/scan` subscription through ROSLIB.js. ROSLIB 2.1 does not include a QoS profile in its subscribe request, so Best Effort compatibility depends on the ROSBridge-side subscription QoS and cannot be confirmed by the frontend alone. When the LiDAR publisher uses Best Effort, verify the ROSBridge subscriber's QoS on the ROS 2 host with `ros2 topic info /scan --verbose`; runtime delivery must also be tested with the live bridge and sensor.

The ROS connection and message handling live under `src/ros/` and `src/hooks/`; map drawing and coordinate helpers are separate from the UI.

## Orbbec Gemini 2 RGB-D camera

Install the official ROS 2 Jazzy driver and image transport plugins if they are
not already present:

```sh
sudo apt install ros-jazzy-orbbec-camera ros-jazzy-image-transport-plugins
```

Build the workspace package that colorizes real depth frames and provides the
point-measurement service:

```sh
cd ~/pengro-mini-rviz/ros2
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to pengro_depth_camera
source install/setup.bash
```

Run these in separate terminals:

```sh
# Gemini 2 RGB and depth driver
cd ~/pengro-mini-rviz/ros2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch orbbec_camera gemini2.launch.py enable_point_cloud:=false
```

```sh
# Depth colorizer and point-measurement service
cd ~/pengro-mini-rviz/ros2
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run pengro_depth_camera depth_camera_node
```

Start rosbridge with `bash scripts/start_rosbridge.sh` from the sourced
workspace and start the frontend with `npm run dev`. The Sensors page shows the
real compressed RGB image and a colorized view derived from raw
`/camera/depth/image_raw` (`16UC1`, millimeters). Black denotes invalid zero
depth; the color scale clips visualization to 0.30–5.00 m. Clicking the depth
view measures the median valid depth in a 7×7 neighborhood from the exact
displayed depth frame. It reports camera-axis Z depth and, when matching
`/camera/depth/camera_info` intrinsics are available, Euclidean range from the
camera. This is a point measurement, not an object-detection or object-size
estimate.

Camera topics used by the UI and depth node:

| Topic | ROS 2 message type | Use |
| --- | --- | --- |
| `/camera/color/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | Actual RGB camera view |
| `/camera/color/camera_info` | `sensor_msgs/msg/CameraInfo` | RGB calibration and image dimensions |
| `/camera/device_status` | `orbbec_camera_msgs/msg/DeviceStatus` | Orbbec hardware connection status |
| `/camera/depth/image_raw` | `sensor_msgs/msg/Image` | Raw `16UC1` depth input in millimeters |
| `/camera/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | Depth calibration and image dimensions |
| `/camera/depth/visualization/compressed` | `sensor_msgs/msg/CompressedImage` | Colorized actual depth view |
| `/pengro/camera/measure_depth` | `pengro_interfaces/srv/MeasureDepth` | Timestamp-matched point measurement |

## Occupancy blueprint and table annotations

The Map page renders the real `/map` OccupancyGrid in world coordinates. Known free and occupied cells are distinct; unknown cells are left unpainted. Its outer explored-space boundary is extracted from known/unknown cell edges, and occupied connected regions are contoured from the map cells. No room rectangle is inferred across unknown space. On save, map storage preserves every OccupancyGrid cell value, including unknown and intermediate probabilities, in `grid.json` and returns the same grid to the UI. The ROS-compatible `map.yaml`/`map.pgm` export is trinary, so intermediate probabilities are represented as unknown there.

Possible-table candidates come from those occupied map regions, not from the live LiDAR rectangle detector. Each region is measured for occupied area, contour perimeter, oriented dimensions, rectangularity, occupied-side coverage, and observed free-space boundary coverage. The default table criteria are side lengths 0.35–3.0 m, perimeter 1.8–8.0 m, rectangularity at least 0.68, occupied-side coverage at least 0.70, and observed-boundary coverage at least 0.85. These are configurable in the Map panel. Candidate footprint dimensions and pose are estimates from occupied cells; they require manual review and are not added as tables automatically.

Click a candidate to review its dimensions and assign a Table ID. Confirmed table geometry, map coordinates, and map-derived evidence are stored in browser local storage separately from the OccupancyGrid; IDs remain keyed to the ROS map frame while the SLAM grid expands or changes origin. Export/import JSON for backups. Since OccupancyGrid has no persistent map-session identifier, review or clear annotations when connecting a different physical map that reuses the same frame name. Table IDs and geometry are synchronized as JSON on `/pengro/semantic_map` in REAL mode; occupancy is deliberately excluded from that definition message.

The companion SLAM Toolbox package and robot-side requirements are documented in [ros2/pengro_slam](../ros2/pengro_slam/README.md). It uses the actual `/scan` range configuration and the `map -> odom -> base_link -> laser_frame` frame chain. Moving-robot mapping requires a real `odom -> base_link` motion estimate; no substitute odometry or TF is provided. The Gemini 2 RGB-D feed and direct depth measurement pipeline are separate from LiDAR/SLAM and use no vision model, person detector, tracker, or object classifier. The Nav2 command server remains external.

### Perception topic contract

The topic types are the proposed `pengro_perception_msgs` interface expected by this frontend:

- `PerceptionStatus`: boolean fields `rgb_connected`, `depth_connected`, `detector_ready`, and optional string `message`.
- `TableOccupancyArray`: a `tables` array with `table_id`, `state`, and `confidence`. `state` may be `UNKNOWN`/`EMPTY`/`OCCUPIED` or numeric `0`/`1`/`2`, respectively. Publish the current state per annotated table; absence of evidence must be `UNKNOWN`, never `EMPTY`.
- `TrackedPersonArray`: a `tracks` array with stable `track_id`, a geometry pose, `confidence`, `table_id`, `posture`, and `interaction_state` (for example `APPROACHING`, `SEATED`, `LEAVING`, or `WALKING`). Use TF2 in the ROS perception node to transform RGB-D person positions from the Gemini 2 optical frame into the occupancy-grid map frame before publishing; the array header must identify that map frame. The frontend only draws map-frame positions, avoiding an incorrect planar transform of a 3D optical-frame pose. Missing-frame and low-confidence tracks are omitted.

Each occupancy row must be based on actual RGB-D evidence. The UI applies a second gate: confidence must be at least 0.8 for three consistent, increasing observations, and an occupancy result becomes `UNKNOWN` if its stream goes stale. Stale tracked-person markers are removed. A reported camera disconnect or missing perception topic is displayed as unavailable; real-mode detections are never simulated.

### Table-check commands

In REAL mode, the command box publishes JSON in `std_msgs/String.data` on `/pengro/table_command`, with `request_id` and `command`. The ROS-side command node should correlate occupancy to the newest camera observations, return its JSON response on `/pengro/table_command/result` (echoing `request_id`), and only report a Nav2 goal/navigation result when confirmed by Nav2 feedback. The frontend does not send movement goals directly. In DEMO mode, only the clearly labeled sample occupancy/customer data is used for local query responses.

Semantic map definitions are stored as JSON in browser local storage, keyed by map frame so grid growth and origin changes do not orphan annotations. Use **Export JSON** and **Import JSON** in Map Annotation to back up or transfer a map. Older JSON files that contain manually managed checkpoints are accepted, but checkpoint data is discarded during migration.

Semantic rendering is implemented in `src/components/map/SemanticLayer.js`; annotations, ROS message normalization, confidence gating, and command UI are kept separate from `App.jsx`. The frontend ROS subscriptions are configured in `src/ros/RosTopics.js`. Occupancy and detection topics still require their separate ROS nodes; the depth-camera node only visualizes real depth and measures clicked pixels.
