# Pengro RF2O and SLAM Toolbox

This workspace uses the real YDLIDAR X2 `/scan` stream for RF2O planar
odometry, then starts SLAM Toolbox. The required frame chain is:

```text
map -> odom -> base_link -> laser_frame
```

- By default, RF2O estimates motion from consecutive scans and publishes
  `/odom` plus the dynamic `odom -> base_link` transform.
- SLAM Toolbox consumes `/scan`, uses `odom` and `base_link`, publishes
  `map -> odom`, and publishes `/map` as `nav_msgs/msg/OccupancyGrid`.
- The existing YDLIDAR launch publishes the static `base_link -> laser_frame`
  mount transform. `pengro_slam.launch.py` does not start another transform
  publisher.

The launch provides two selectable mapping profiles:

| Profile | RF2O output | EKF output | `odom -> base_link` owner |
|---|---|---|---|
| `baseline` (default) | `/odom`, TF enabled | Not started | RF2O |
| `fusion` (guarded) | `/odom`, TF disabled | `/odometry/filtered`, TF enabled | EKF |

In fusion mode, the EKF consumes only RF2O forward velocity (`linear.x`) and
the bias-conditioned standalone Gemini gyro topic `/camera/gyro/calibrated`.
`robot_localization` transforms the gyro vector into `base_link` using the
measured IMU TF; only its base-frame yaw rate is fused. RF2O yaw rate, IMU
orientation, and acceleration are excluded. SLAM Toolbox continues to consume
the original `/scan`, uses the selected `odom -> base_link` transform at scan
timestamps, and publishes `/map`. The Mini-RViz `/scan` and `/map` interfaces
and Start/Finish/Save/Load service behavior remain unchanged.

Select `mapping_profile:=baseline` or `mapping_profile:=fusion`. The default is
`baseline`; the old `enable_ekf:=true` argument remains as a compatibility
alias for selecting fusion.

Fusion is calibration-required and launch-blocked until RF2O timing/covariance,
a new stationary IMU calibration, timestamp behavior, the standalone IMU
frame, controlled gyro-axis/sign, and physical sensor extrinsics are validated.
Fusion requires a separate measured extrinsics YAML with
`base_link -> camera_link` and `base_link -> laser_frame`; the checked-in
extrinsics file intentionally contains pending values. The user must also
provide explicit validation acknowledgements and a measured IMU frame ID.
No calibration values are invented here.

At Start Mapping, readiness checks that `/scan`, the expected RF2O `/odom`
publisher, SLAM Toolbox, `/map`, and the required TF edges are live. It
validates the latest map grid, verifies an actual `map -> odom` message from
SLAM Toolbox, checks the actual `odom -> base_link` transform timestamp and
owner, and verifies TF at recent `/scan` timestamps already covered by the
latest odometry TF sample (a scan newer than the TF publication frontier is
not treated as a missing transform). It rejects duplicate scan, odometry, and
map publishers. In this
ROS 2 Jazzy runtime, `rclpy` TF callback metadata may not expose
`publisher_gid`. In that case readiness still requires the actual TF edge
message and a unique DDS participant-to-node match with the selected odometry
or map publisher; the service response explicitly reports reduced ownership
confidence. An endpoint by itself is not treated as proof that it sent an edge.
RF2O is the expected `odom -> base_link` owner in baseline mode; EKF is the
expected owner in fusion mode, while SLAM Toolbox must own `map -> odom`. It
also checks `/odom` forward-velocity covariance, `/odometry/filtered`, the IMU
timestamp/frame/covariance, and the required sensor TF chain.

The Start workflow waits for a new valid `/map` message with a strictly
advancing header timestamp after SLAM reset, then rechecks readiness before
showing mapping as active. A valid last map is required before reset, but it
need not still be publishing while SLAM is paused after Finish.

**Fusion is not ready for activation. Keep `mapping_profile:=baseline` and do
not set validation acknowledgements.** The physical `base_link` datum,
measured extrinsics, and RF2O covariance/timing remain unresolved. The
65-second stationary RF2O baseline showed 0.152 m net XY displacement and
-190.26 degrees unwrapped yaw change; pose covariance remains unpopulated.
The standalone gyro timestamp experiment returned zero samples. Phase 8A's
combined gyro stream had 42 backward intervals and 71 gaps above 1.5 nominal
periods, so its report is rejected for fusion. Controlled gyro-axis/sign
validation and a hardware fusion run remain required. Offline tests cannot
establish physical geometry, validate sensor statistics, or prove live TF
continuity.

The verified Phase 8A combined-stream optical-frame rotation into `camera_link` is
`R_camera_imu = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]`. Thus
`omega_camera = R_camera_imu * omega_imu_optical`, or
`(omega_camera_x, omega_camera_y, omega_camera_z) =
(omega_imu_z, -omega_imu_x, -omega_imu_y)`. This does not determine the
base-frame axes: `omega_base = R_base_camera * R_camera_imu * omega_imu_optical`,
and `R_base_camera` remains unknown until physically calibrated. Do not assume
the standalone gyro uses the same frame ID as the combined stream, or select
and remap a base gyro axis by assuming `base_link` and `camera_link` are aligned.

## Gemini 2 data capture and physical calibration

First verify that no Gemini driver is already running. Do not start a duplicate.
If it is absent, start the driver in its own terminal (it will not stop or
replace the active LiDAR/SLAM processes):

```sh
source /opt/ros/jazzy/setup.bash
ros2 launch orbbec_camera gemini2.launch.py \
  enable_accel:=true enable_gyro:=true \
  accel_rate:=100hz gyro_rate:=100hz \
  enable_sync_output_accel_gyro:=false enable_point_cloud:=false
```

In another sourced workspace terminal, discover the actual topic/type and
publisher before recording. The future fusion profile uses standalone
`/camera/gyro/sample`; baseline camera launch keeps its combined output
default. Do not treat either name as proof of live publication:

```sh
ros2 topic list -t | grep -E 'gyro_accel|imu'
ros2 topic info /camera/gyro/sample -v
ros2 topic echo /camera/gyro/sample --once
```

Secure the camera rigidly on the robot frame, stop all motion, and leave the
setup stationary for the capture interval. For a future fusion calibration,
record a 30-second standalone gyro sample to a new output path:

```sh
ros2 run pengro_slam imu_calibration --ros-args \
  -p imu_topic:=/camera/gyro/sample \
  -p duration_sec:=30.0 \
  -p nominal_rate_hz:=100.0 \
  -p output_csv:=~/gemini2_stationary.csv
```

This writes raw samples to the CSV and measured statistics to the same basename
with `.json`. The JSON includes accelerometer/gyro per-axis means and sample
variances, the full measured gyro sample-covariance matrix, gyro stationary mean
(a bias estimate only while truly stationary), arrival/header rate, timestamp
duplicates/backward/zero stamps and gaps, frame IDs, and driver-reported
covariances. Acceleration mean includes gravity.
Orientation is reported unavailable when `orientation_covariance[0] == -1`.
The tool does not infer a base-frame axis alignment or mounting transform.
The conditioner subtracts only gyro bias and preserves the message frame,
acceleration, and orientation fields.
Repeat the stationary capture with the camera held in each of the six
axis-aligned orientations if you need to verify the IMU axis signs against
gravity; do not use that procedure as a substitute for measuring the installed
camera-to-robot extrinsic.

Analyze the Phase 8A MCAP bag without starting or changing any ROS nodes. This
historical bag contains the combined stream; its report is not valid for fusion
because timestamp regressions/gaps were measured. Use a new output path;
offline mode refuses to overwrite an existing report:

```sh
source /opt/ros/jazzy/setup.bash
ros2 run pengro_slam imu_calibration \
  --offline-bag ~/pengro-mini-rviz/ros2/path/to/stationary_bag \
  --imu-topic /camera/gyro_accel/sample \
  --output-json ~/pengro-mini-rviz/ros2/path/to/new_imu_report.json
```

The offline report records the MCAP SHA-256, computes gyro bias as the sample
mean and the full 3x3 covariance with denominator `N-1`, reports an IID-only
standard error/95% interval with its temporal-correlation caveat, separates
header and bag-record timestamp order, and composes available `/tf_static`
transforms. It marks the calibration not ready when timestamps or required
physical frame/rotation validation are unresolved. It never uses acceleration
for EKF or infers robot yaw from an optical-frame gyro axis.

Before fused launch, measure and provide:

1. The robot's `base_link` origin definition and axis convention (`x` forward,
   `y` left, `z` up, in meters).
2. The exact IMU `header.frame_id` from the real topic.
3. The IMU sensing origin's translation `(x, y, z)` from `base_link` origin,
   in meters, including signs.
4. The full IMU-frame-to-`base_link` rotation (a measured roll/pitch/yaw or
   rotation matrix/quaternion, not "camera looks forward").
5. The corresponding static TF/URDF source and confirmation that the camera
   is rigidly mounted to the moving robot.

Add the measured transform to the existing robot TF/URDF setup; do not use an
identity guess. The launch validates that the report frame is
`camera_accel_gyro_optical_frame` (or the explicitly configured
`expected_imu_frame_id`), that timing diagnostics agree, and that the measured
gyro covariance is valid. It refuses to start EKF unless
`tf_geometry_validated:=true`; do not set that flag while the base datum/axes
or sensor extrinsics remain unknown. At mapping start, readiness checks the
live TF from `base_link` to the actual IMU frame. RF2O's twist covariance/timing
also requires controlled validation before setting
`ekf_inputs_validated:=true`.

The historical `~/gemini2_imu_calibration.json` predates the full covariance
and corrected timestamp diagnostic fields. Its saved gap count conflicts with
the raw CSV intervals, so it is intentionally rejected by the stricter
conditioner/launch validation. Keep the existing files; create a new report
under a different output name after reviewing the stationary setup.

Only after all physical checks and validations pass, and with explicit
operator approval, an operator may select the fusion profile. This is a
template only and must not be run with placeholder values:

```sh
IMU_FRAME='<measured-frame-id>'
IMU_REPORT='<new-stationary-report.json>'
EXTRINSICS='<measured-extrinsics.yaml>'
ros2 launch pengro_slam pengro_slam.launch.py \
  mapping_profile:=fusion ekf_inputs_validated:=true \
  tf_geometry_validated:=true \
  require_gemini_imu:=true gemini_imu_validated:=true \
  gyro_axis_validated:=true \
  imu_topic:=/camera/gyro/sample \
  expected_imu_frame_id:="$IMU_FRAME" \
  imu_calibration_file:="$IMU_REPORT" \
  sensor_extrinsics_file:="$EXTRINSICS"
```

Do not pass the acknowledgement flags before reviewing the calibration,
physically measuring the base and sensor transforms, and completing controlled
gyro-axis/sign validation. The checked-in extrinsics file is pending and is
rejected by this launch guard. Fusion mode disables RF2O TF and enables EKF TF;
readiness then verifies the EKF-owned edge at recent `/scan` timestamps before
Mini-RViz can reset SLAM Toolbox.

## Gemini timestamp and extrinsic calibration tools

The installed Orbbec ROS driver is version 2.10.7. Its timestamp path was
checked against the matching driver source:

- `time_domain` supports `device`, `system`, and `global`. The ROS IMU header is
  converted from the selected SDK frame timestamp. In synchronized accel/gyro
  output, that header timestamp is selected from the accelerometer frame while
  the angular-velocity values come from the paired gyro frame.
- `timestamp_clock_type` supports `realtime` and `monotonic`; an empty setting
  leaves the SDK clock type unchanged. The installed SDK XML selects
  `Realtime` through `ClockSource`. Its Gemini 2 section also sets
  `GlobalTimestampFitterEnable=false`,
  `GlobalTimestampFitterInterval=1000` ms, and
  `GlobalTimestampFitterQueueSize=100`. The disabled fitter is a candidate to
  compare, not a proven cause of the Phase 8A regressions.
- The driver declares `enable_sync_host_time=true` and
  `time_sync_period=60.0` seconds, although the installed Gemini launch does
  not expose these arguments. The driver invokes one host sync at device
  connection; its recurring timer runs only when host sync is enabled and
  `time_domain` is not `global`. In that recurring path, the driver disables
  SDK global timestamp mode. Therefore setting host sync false does not avoid
  the one connection-time sync.
- `frame_timestamp_csv_file` enables driver CSV logging. In synchronized IMU
  mode, the `_imu.csv` output separately records SDK device-domain, global,
  system, host-arrival, and host-publish times for both accel and gyro frames.
  Device-domain means the SDK's device timestamp, not proof of an untouched
  sensor-register counter. Values are written in seconds to six decimal
  places. The Phase 8A header regressions (42 backward intervals) were not
  logged with these parallel clocks, so their exact clock source remains
  unproven.

The relevant time controls are `time_domain`, `timestamp_clock_type`,
`enable_sync_host_time`, and `time_sync_period`, plus the SDK XML's
`ClockSource` and `GlobalTimestampFitter{Enable,Interval,QueueSize}`. The
installed launch exposes only `time_domain` and `timestamp_clock_type`; the
isolated experiment exposes host-sync controls without changing production
defaults.

The isolated experiment launch exposes those parameters without editing the
production camera launch. It enables the RGB stream because Gemini 2's driver
fails initialization when all image streams are disabled; depth, IR,
point-cloud output, and TF remain disabled. The RGB stream is published but
not recorded by the gyro capture utility. The IMU ranges match the Gemini 2
launch defaults (`4g` accel and `1000dps` gyro). The driver is namespaced under
`/camera`, so the combined and standalone topics are `/camera/gyro_accel/sample`
and `/camera/gyro/sample`. It refuses to start if any derived `_imu.csv`,
`_accel.csv`, `_gyro.csv`, or `_color.csv` output already exists. Run it only in
a controlled capture window when no other Gemini driver is active. It does not
launch SLAM, EKF, RF2O, or publish TF. `enable_sync_output_accel_gyro:=true`
(the default) reproduces the combined Phase 8A topic. Set it false for
standalone gyro capture; that message carries the gyro frame's selected
timestamp rather than the combined message's accel-frame stamp.

Create a new run directory for each configuration. Example below captures the
device-domain/realtime/no-periodic-sync case; run additional configurations
with distinct directories and matching metadata flags:

```sh
source /opt/ros/jazzy/setup.bash
source ~/pengro-mini-rviz/ros2/install/setup.bash
RUN_DIR="$HOME/pengro-mini-rviz/ros2/imu_timestamp_captures/device_realtime_sync_off_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN_DIR"

# Terminal 1: isolated camera driver; do not run if another Gemini driver is active.
ros2 launch pengro_slam imu_timestamp_sync_experiment.launch.py \
  time_domain:=device timestamp_clock_type:=realtime \
  enable_sync_host_time:=false time_sync_period:=60.0 \
  frame_timestamp_csv_file:="$RUN_DIR/driver.csv"

# Terminal 2: record original IMU header stamps, raw gyro vectors, and host clocks.
ros2 run pengro_slam sensor_calibration_tools capture-gyro \
  --run-id device_realtime_sync_off \
  --duration-sec 60 \
  --imu-topic /camera/gyro_accel/sample \
  --output-csv "$RUN_DIR/gyro.csv" \
  --time-domain device --timestamp-clock-type realtime \
  --timestamp-stream accel \
  --enable-sync-host-time false --time-sync-period-sec 60.0 \
  --nominal-rate-hz 100 \
  --driver-timestamp-csv "$RUN_DIR/driver_imu.csv"
```

The driver CSV is flushed when the camera process exits. After the capture,
stop only the isolated driver, then analyze this run together with other
`gyro.csv` captures (each has a `.meta.json` sidecar):

```sh
ros2 run pengro_slam sensor_calibration_tools analyze-timestamps \
  --capture-csv "$RUN_DIR/gyro.csv" \
  --output-json "$RUN_DIR/timestamp_report.json"
```

Useful comparisons include `device` with host sync false/true, `system` with
host sync false/true, and `global` with host sync false; repeat selected runs
with `timestamp_clock_type:=monotonic`. Each capture records the original ROS
header and callback wall/monotonic times. The report retains ordered raw
timestamps and counts duplicates, backward intervals, and gaps; it never
sorts, rewrites, or repairs stamps. It also retains the original ROS
sec/nanosec fields and driver CSV timestamp strings. Because these streams
have no shared sample identifier, it reports driver and ROS sequences
separately and does not infer sample alignment from matching row counts.
Supply all run CSVs as repeated
`--capture-csv` options for a cross-run summary. Keep each run ID and directory
unique because capture/report outputs are exclusive-create.

The separate [`sensor_extrinsics_pending.yaml`](config/sensor_extrinsics_pending.yaml)
records `base_link -> camera_link` and `base_link -> laser_frame` as pending,
with no guessed values. It retains the Phase 8A optical-to-camera rotation as
a reference and records the prior `base_link -> laser_frame` TF only as an
unvalidated reference. Validate the file without publishing TF:

```sh
ros2 run pengro_slam sensor_calibration_tools validate-extrinsics \
  --config "$(ros2 pkg prefix pengro_slam)/share/pengro_slam/config/sensor_extrinsics_pending.yaml"
```

The validator checks parent/child direction, finite translation, and unit
quaternion norm. It never normalizes values or publishes a transform.

For a controlled gyro-axis run, rigidly secure the robot, use a measured
rotation about a known axis, record raw data with `capture-gyro`, and note the
known rotation vector **in the captured IMU frame**. That vector cannot be
derived from a robot-frame turn until `base_link -> camera_link` is physically
measured. Use standalone gyro output so the integration stamp comes from the
gyro frame:

```sh
ROT_DIR="$HOME/pengro-mini-rviz/ros2/imu_rotation_captures/gyro_rotation_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$ROT_DIR"

# Terminal 1: use an isolated fresh run directory and no existing Gemini driver.
ros2 launch pengro_slam imu_timestamp_sync_experiment.launch.py \
  time_domain:=device timestamp_clock_type:=realtime \
  enable_sync_host_time:=false enable_sync_output_accel_gyro:=false \
  time_sync_period:=60.0 frame_timestamp_csv_file:="$ROT_DIR/driver.csv"

# Terminal 2: capture the standalone gyro topic and its original gyro-frame stamp.
ros2 run pengro_slam sensor_calibration_tools capture-gyro \
  --run-id gyro_rotation_device_realtime \
  --duration-sec 30 \
  --imu-topic /camera/gyro/sample \
  --output-csv "$ROT_DIR/rotation.csv" \
  --time-domain device --timestamp-clock-type realtime \
  --timestamp-stream gyro \
  --enable-sync-host-time false --time-sync-period-sec 60.0 \
  --nominal-rate-hz 100 \
  --driver-timestamp-csv "$ROT_DIR/driver_gyro.csv"
```

Stop only the isolated camera process, then validate timestamp order with
`analyze-timestamps`. Analyze the rotation only after that validation:

```sh
ros2 run pengro_slam sensor_calibration_tools analyze-rotation \
  --capture-csv "$ROT_DIR/rotation.csv" \
  --integration-clock header \
  --bias-rad-s <measured-x> <measured-y> <measured-z> \
  --reference-vector <imu-x> <imu-y> <imu-z> \
  --reference-angle-deg <measured-signed-angle> \
  --tolerance-deg <operator-set-tolerance> \
  --output-json "$RUN_DIR/axis_report.json"
```

The analyzer reports raw and bias-corrected means and trapezoidally integrates
gyro values only when the selected timestamps are strictly increasing. It
does not fall back to callback time or infer optical-Z as robot yaw. Without
an operator-supplied physical reference, axis/sign validation remains
pending. No timestamp or rotation capture was run as part of this software
stage.

## Comparable real-hardware runs

Run both captures on the same route, at similar speed, in an unchanged
environment. Record an independent reference trajectory or measured start/end
poses; without ground truth, a bag alone cannot establish absolute position or
yaw drift.

For the baseline launch (`mapping_profile:=baseline`), record:

```sh
mkdir -p ~/bags
ros2 bag record -o ~/bags/gemini_lidar_baseline \
  /scan /odom /tf /tf_static /map
```

For a separately approved and calibrated fusion run, record:

```sh
mkdir -p ~/bags
ros2 bag record -o ~/bags/gemini_lidar_fusion \
  /scan /odom /camera/gyro/sample \
  /camera/gyro/calibrated /odometry/filtered \
  /tf /tf_static /map
```

Stop each recorder after the same route is complete. Compare integrated
odometry against the external reference, transform gaps, timestamp/rate
statistics from the IMU report, and map wall alignment/duplication using the
same reference geometry. Do not interpret a smoother trace alone as improved
accuracy. Real baseline and IMU captures have been collected in earlier phases,
but the required covariance/geometry validations are incomplete and there is
no comparable real-hardware baseline-versus-EKF A/B result.

RF2O is included from the upstream ROS 2 `ros2` branch at commit
`b38c68e46387b98845ecbfeb6660292f967a00d3`. Its GPL-3.0 license is retained
in the package. Two initialization safeguards are patched locally: the
default zero pose uses a valid identity quaternion, and RF2O retries its first
scan if the laser-to-base transform is not yet available.

## Build

From a ROS 2 Jazzy shell:

```sh
cd /path/to/pengro-mini-rviz/ros2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

RF2O requires the existing ROS message/TF dependencies, Eigen, and Boost. The
RF2O node is started by the Pengro launch file; do not start a second RF2O
instance.

## Launch on the robot

Start the YDLIDAR driver first, using its X2 parameters and existing static
mount transform. For the driver workspace used on this robot:

```sh
source /opt/ros/jazzy/setup.bash
source ~/ydlidar_ros2_ws/install/setup.bash
ros2 launch ydlidar_ros2_driver ydlidar_launch.py \
  params_file:=/home/thanusree/ydlidar_ros2_ws/src/ydlidar_ros2_driver/params/X2.yaml
```

If the driver is already running, do not launch another copy. Confirm
`base_link -> laser_frame` exists, then, from a shell with the Pengro workspace
sourced, start RF2O followed by SLAM Toolbox:

```sh
ros2 launch pengro_slam pengro_slam.launch.py
```

With the default `mapping_profile:=baseline`, the launch configures RF2O with
`laser_scan_topic: /scan`,
`odom_topic: /odom`, `base_frame_id: base_link`,
`odom_frame_id: odom`, `publish_tf: true`, and
`init_pose_from_topic: ''`. The empty initialization topic makes RF2O start at
the default zero pose rather than wait for ground-truth odometry. RF2O obtains
the `base_link <- laser_frame` mount transform from TF. SLAM Toolbox starts
after the RF2O process has started.

The SLAM configuration uses the X2's active 0.1–8.0 m range limits, `map`,
`odom`, `base_link`, and `/scan`; it does not create odometry or a substitute
map.

The baseline launch above has RF2O as the `odom -> base_link` owner. In an
approved fusion run, verify `/odom` has one RF2O publisher,
`/camera/gyro/calibrated` has one conditioner publisher,
`/odometry/filtered` has one EKF publisher, EKF is the sole
`odom -> base_link` TF publisher, and SLAM Toolbox remains the sole
`map -> odom` publisher. Never launch this stack on top of already running
copies of these nodes.

## Verify before mapping

Check that there is exactly one publisher for the dynamic odometry transform
(RF2O), one for `map -> odom` (SLAM Toolbox), and one for the static laser
mount (the existing driver launch):

```sh
ros2 topic info /scan -v
ros2 topic info /odom -v
ros2 topic info /map -v
ros2 topic info /tf -v
ros2 topic info /tf_static -v
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map odom
```

`/odom` must contain `nav_msgs/msg/Odometry` with frames `odom` and
`base_link`; `/map` must contain a real `nav_msgs/msg/OccupancyGrid`. Move the
robot slowly through a static environment with visible scan features and
confirm `odom -> base_link` changes with motion. Do not claim mapping success
from a stationary scan or merely from the presence of the topics.

RF2O is planar scan matching, not wheel odometry. It can drift or fail in
feature-poor/ repetitive environments, with large motion between scans, or
when scans are dominated by moving objects, glass, or other unreliable
returns. It does not estimate height, roll, or pitch. Live motion and mapping
quality must be verified on the robot.

## Save and display a real occupancy map

While SLAM Toolbox is publishing the live `/map`, use its existing save
service to write the actual occupancy grid as a standard YAML/image pair:

```sh
mkdir -p ~/maps
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
  "{name: {data: '$HOME/maps/pengro_map'}}"
```

The returned `result` must be `0` (`RESULT_SUCCESS`). The resulting
`~/maps/pengro_map.yaml` and image contain only the map received from `/map`.
To preserve the SLAM pose graph as well, serialize it separately:

```sh
ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$HOME/maps/pengro_posegraph'}"
```

To resume with that saved pose graph, start the robot's LiDAR and the Pengro
SLAM launch as usual, then restore it:

```sh
ros2 service call /slam_toolbox/deserialize_map \
  slam_toolbox/srv/DeserializePoseGraph \
  "{filename: '$HOME/maps/pengro_posegraph', match_type: 1, initial_pose: {x: 0.0, y: 0.0, theta: 0.0}}"
```

The restored SLAM Toolbox publishes the real occupancy grid on `/map`, which
Mini-RViz consumes using its width, height, resolution, origin position, and
origin orientation. The YAML/image pair is a standard saved occupancy map;
loading that pair directly through `map_server` requires the separate Nav2
`nav2_map_server` package, which is not installed in this workspace.

## Mini-RViz mapping workflow

Build the workspace after adding the map-storage package, then source the
workspace in both the SLAM and rosbridge shells:

```sh
cd /path/to/pengro-mini-rviz/ros2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The existing `pengro_slam.launch.py` starts the map-storage service alongside
RF2O and SLAM Toolbox, and starts the single `pengro_explorer` node that serves
`/pengro/exploration` and subscribes to the real `/map`. The explorer is
respawned if its process exits. If an already-running SLAM launch predates this
explorer integration, start only the missing node with
`ros2 run pengro_explorer explorer`; do not launch the full SLAM stack again
while its existing nodes are still running.

Start rosbridge through the workspace launcher so the
rosbridge Python process inherits both the Jazzy and generated workspace
Python paths:

```sh
cd /path/to/pengro-mini-rviz/ros2
bash scripts/start_rosbridge.sh
```

The launcher sources both `/opt/ros/jazzy` and this workspace's
`install/setup.bash`, then uses `/usr/bin/python3` to verify the generated
interfaces and rosbridge's own service loader for `ManageExploration`. A
running process keeps the environment it inherited when it started. Do not
start a duplicate or restart an active rosbridge without approval; after an
approved restart, use this script. Directly launching rosbridge from a shell
that sourced only `/opt/ros/jazzy` cannot import `pengro_interfaces`. Storage
defaults to `~/.ros/pengro_maps`; override it with
`map_directory:=/path/to/maps` on the SLAM launch command.

On the Map page, **Start Mapping** resets the current SLAM pose graph and
unpauses measurements after readiness succeeds; concurrent Start requests are
coalesced so they cannot issue duplicate resets. Mapping processes are owned
by the launch file rather than spawned by button clicks. Start does not drive
the robot. Physically move the robot through the environment and check that
`/map` changes. **Finish Mapping**
asks the explorer to finish its current exploration goal, then calls
`/slam_toolbox/pause_new_measurements` and requires a successful response and
a valid final OccupancyGrid before the UI marks mapping complete. It does not
stop ROS nodes. The last received OccupancyGrid remains available for saving
and is shown as a colored floorplan.

The live `/map` subscription expects `nav_msgs/msg/OccupancyGrid` in the
configured `map` frame. Mini-RViz rejects messages with malformed ROS
timestamps, invalid dimensions or resolution, a cell count other than
`width * height`, invalid occupancy values, non-finite origin coordinates, or
a zero quaternion. Occupancy values follow ROS conventions: `-1` is unknown,
`0` is free, and `1` through `100` are occupancy probabilities. The header
stamp, map-load time, frame, full origin pose, dimensions, resolution, and
occupancy cells are retained for saving.

After finishing, enter a map name and select **Save Map**. Mini-RViz refreshes
the stored-map list and asks before replacing an existing name. The
`/pengro/map_storage` service validates the grid and atomically stages its
files; failures are returned as `success: false` with a message, and failed
writes leave an existing saved map intact. `grid.json` is the lossless
Mini-RViz format: it stores the exact OccupancyGrid values and metadata. The
ROS-compatible `map.yaml`/`map.pgm` export is trinary: occupied cells become
black, free cells white, and unknown cells gray. Intermediate probabilities
are represented as unknown in the image; the original probabilities remain in
`grid.json`. YAML stores the planar x/y origin and yaw; `grid.json` retains the
complete 3D origin pose. The service contract has no overwrite-confirmation field, so
direct service clients must use a new name or otherwise explicitly authorize a
same-name replacement; the UI is the path that prompts before replacement.

**Load Map** reads the stored grid and displays it in Mini-RViz. It does not
publish that grid on `/map`, alter SLAM Toolbox, restore a pose graph, or resume
localization. The UI confirms that it loaded the map for display only. Loading
the YAML into a separate ROS map consumer is also distinct from restoring the
SLAM pose graph.
The map editor works on a copy; it supports area selection, wall/floor
painting, erasing, undo/redo, pan/zoom, cancel, and saving edits. Replacing an
existing map requires confirmation and is committed through a staged
directory replacement so failed writes leave the original intact.

For read-only hardware checks, do not launch another driver or SLAM stack:

```sh
source /opt/ros/jazzy/setup.bash
source ~/pengro-mini-rviz/ros2/install/setup.bash
ros2 topic info /scan -v
ros2 topic info /odom -v
ros2 topic info /map -v
ros2 node info /slam_toolbox
```

In separate terminals, check arrival rates and inspect one real map message:

```sh
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic hz /map
ros2 topic echo /map --once
```

Confirm the `/scan` subscriber list includes SLAM Toolbox. In the actual map
message check `header.frame_id == map`, a valid nonzero header timestamp,
positive resolution and dimensions, a finite origin pose, and exactly
`width * height` data values in `[-1, 100]`. Manually move the rigidly mounted
sensor/robot assembly (not the sensors independently), then confirm the map
cells or dimensions change. Use **Finish Mapping**, then **Save Map** and
**Load Map** in Mini-RViz. Confirm the saved files under
`~/.ros/pengro_maps/<name>/` and that the loaded display is explicitly only a
stored map. Do not start autonomous exploration.

To validate one real `/map` message and print a grid signature, pipe the
one-shot topic output through the ROS Python environment:

```sh
ros2 topic echo /map --once | python3 -c "
import hashlib, json, math, sys, yaml
m = yaml.safe_load(sys.stdin)
i, h, d = m['info'], m['header'], m['data']
s, ml = h['stamp'], m['info']['map_load_time']
o = i['origin']
assert h['frame_id'] == 'map'
assert s['sec'] >= 0 and 0 <= s['nanosec'] < 1000000000
assert s['sec'] * 1000000000 + s['nanosec'] > 0
assert ml['sec'] >= 0 and 0 <= ml['nanosec'] < 1000000000
assert i['width'] > 0 and i['height'] > 0 and i['resolution'] > 0
assert len(d) == i['width'] * i['height']
assert all(isinstance(v, int) and -1 <= v <= 100 for v in d)
pose = [o['position'][k] for k in ('x', 'y', 'z')] + [o['orientation'][k] for k in ('x', 'y', 'z', 'w')]
assert all(math.isfinite(v) for v in pose)
assert math.hypot(*pose[3:]) > 0
grid = [h['frame_id'], i['width'], i['height'], i['resolution'], pose, d]
print('cells=', len(d), 'unknown=', d.count(-1), 'sha256=', hashlib.sha256(json.dumps(grid, separators=(',', ':')).encode()).hexdigest())
"
```

Run that signature command once before and once after manually moving the
rigid sensor assembly; a changed signature verifies the grid content or
geometry changed, while excluding the changing message timestamp.

The equivalent SLAM Toolbox map export service (separate from Mini-RViz's
`/pengro/map_storage` workflow) is:

```sh
mkdir -p ~/maps
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
  "{name: {data: '$HOME/maps/phase7d_map'}}"
```

Require `result: 0` and verify the resulting YAML and image. This exports the
current occupancy map; it does not serialize or resume the SLAM pose graph.

For continuing SLAM from a saved pose graph, use the separate
`serialize_map`/`deserialize_map` commands documented above. Starting a new
mapping session intentionally resets the current SLAM graph.
