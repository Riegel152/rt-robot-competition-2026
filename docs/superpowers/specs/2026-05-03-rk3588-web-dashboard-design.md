# RK3588 Web Dashboard Design

## Background

RViz crashes on the current RK3588 desktop session because the OGRE/OpenGL stack is unstable in this VNC environment. We still need a first-class visual tool for debugging the robot, so the dashboard will move visualization to a browser-based UI that is simple, local, and reliable.

## Goals

- Show live LiDAR data from `/scan`.
- Show robot base pose history as a trajectory trail.
- Show distance values in a compact numeric panel.
- Run as a fullscreen browser page on the RK3588 desktop.
- Work with the existing ROS Noetic workspace and avoid extra runtime dependencies.

## Non-Goals

- No SLAM map building.
- No navigation UI.
- No replacement for the robot control stack.
- No dependency on RViz, ROSBridge, or external frontend frameworks.

## Proposed Architecture

### Backend

Add a small Python ROS node under `rt_robot_bringup` that:

- subscribes to `/scan` (`sensor_msgs/LaserScan`)
- subscribes to `/base/state` (`rt_robot_msgs/BaseState`)
- keeps the latest message snapshot in memory
- computes distance summaries from the scan
- maintains a ring buffer of recent pose samples for the trajectory trail
- serves a local HTTP API and the static UI assets
- uses only `rospy` and the Python standard library for the web server layer

The server should listen on `0.0.0.0:8085` by default.

### Frontend

Add a single-page web app with:

- a large canvas for scan + trajectory rendering
- a right-side status column with pose, distances, battery, estop, and freshness
- a bottom status strip with ROS connection and data age
- client-side polling at 5-10 Hz is enough; no websocket layer is required

The page should be utilitarian, dense, and readable at a glance.

## Data Model

### Scan

From `/scan`, keep:

- `stamp`
- `frame_id`
- `angle_min`
- `angle_increment`
- `range_min`
- `range_max`
- `ranges`

Derived values:

- `nearest_distance`
- `front_distance`
- `left_distance`
- `right_distance`
- `scan_rate_hz`

Sector rules:

- front: `-20deg` to `+20deg`
- left: `60deg` to `120deg`
- right: `-120deg` to `-60deg`

Ignore `inf`, `nan`, and out-of-range values when computing minima.

### Pose

From `/base/state`, keep:

- `x`
- `y`
- `yaw`
- `battery`
- `estop`
- `stamp`

Derived values:

- `pose_age`
- `trajectory_points`

Trajectory rules:

- store the last 500 pose samples
- append a new point only when the pose changes by more than 1 cm or 1 degree, so static samples do not create a fake line
- draw the path in world coordinates on the canvas

Important note: the current bridge already publishes `x/y/yaw`, but they may still be placeholders until the STM32 side is upgraded. The dashboard must display whatever arrives without inventing odometry on its own.

## UI Behavior

- The canvas should show the current robot pose as an arrow.
- The LiDAR scan should render as rays or points around the robot.
- The trajectory should remain visible as a breadcrumb trail.
- The dashboard should auto-highlight stale data when scan or pose updates stop.
- If pose data is missing or flat, the trail panel should say so clearly.

## Integration

Add a dedicated launch target for the dashboard and a startup script that:

1. sources the project ROS environment
2. starts the normal demo stack
3. starts the dashboard server
4. opens Chromium in fullscreen or app mode when a desktop session is available

This should become the recommended visual entry point for RK3588 debugging.

## Failure Handling

- If `/scan` is missing, show a warning banner and keep the last known scan frozen.
- If `/base/state` is missing, show the trajectory as paused.
- If the dashboard server starts but the browser cannot launch, print the URL so the page can be opened manually.
- If the ROS master is unavailable, show a clear connection error in the UI instead of a blank page.

## Files To Add Or Update

- `ros_ws/src/rt_robot_bringup/scripts/web_dashboard_server.py`
- `ros_ws/src/rt_robot_bringup/launch/web_dashboard.launch`
- `ros_ws/src/rt_robot_bringup/web_dashboard/index.html`
- `ros_ws/src/rt_robot_bringup/web_dashboard/app.js`
- `ros_ws/src/rt_robot_bringup/web_dashboard/styles.css`
- `scripts/start_demo_web.sh`
- `ros_ws/src/rt_robot_bringup/CMakeLists.txt`
- `ros_ws/src/rt_robot_bringup/package.xml`
- `README.md`
- `STARTUP.md`

## Acceptance Criteria

- Running the new startup script opens a fullscreen dashboard on the RK3588 desktop.
- The dashboard shows `/scan` status and at least the four distance values.
- The dashboard shows a trajectory trail based on `/base/state`.
- The page remains usable inside VNC without RViz.
- The UI is still readable when the scan stream or pose stream stops.
