# CLAUDE.md

Guidance for AI coding sessions working in this repository. User-facing docs: `README.md`.

## What this is

The localization deployment for a Mullet drone (Orin Nano, ROS 2 Jazzy, PX4 1.17): a Compose
project that pins images from `mullet-drivers` (sensors), `mullet-vio` and `mullet-lio`
(estimators), holds the drone's sensor configs and calibration in `config/`, and builds one image
of its own with `px4_ev_bridge` and `ros2 bag`. All images come from CI on GHCR; the drone pulls
and never builds.

Driver or estimator code and image builds belong in their repos, not here. A new estimator is an
image there plus, here, a compose service, a profile on `ev_bridge`, and its output topic as
`ODOMETRY_TOPIC`.

## Rules

- **The bridge reads standard odometry** (nav_msgs/Odometry, REP 103: z-up world, FLU body, twist
  in the child frame) on `localization/odometry`, remapped from the estimator's topic. An estimator
  that breaks the convention (VINS-Fusion publishes its twist in the world frame) gets a relay,
  not a branch in the bridge.
- **`px4_ev_bridge` is the only `/fmu/in` writer here**, and only for
  `/uav_N/fmu/in/vehicle_visual_odometry` (`uav_N` = `DRONE_ID` in `/etc/mullet/drone.env`). It defaults to shadow mode (`publish_to_px4: false`,
  `/uav_N/localization/vehicle_odometry`). Do not change that default.
- The frame math (`mullet_localization/src/frames.cpp`) and the divergence guard (`src/guard.cpp`) have
  no ROS includes and are covered by `test/test_frames.cpp` and `test/test_guard.cpp` (gtest, Eigen
  only). Any change there needs a test that fails without it.
- Camera parameters use the type the driver declares (`depth_module.emitter_enabled: 0`, not `false`):
  a wrong type is dropped with only a WARN. After changing `config/realsense/d435i.yaml`, check the
  driver log (`scripts/test-on-orin.sh` prints rejected settings).
- PX4 parameters and the bridge mode (`PUBLISH_TO_PX4`) belong to a profile in
  [mullet-px4](https://github.com/skymule-ai/mullet-px4): change them there, not in `.env` or QGC.
- `/uav_N/livox/lidar` is `livox_ros_driver2/CustomMsg`. The message package is copied from the
  mullet-drivers Livox image (`LIVOX_IMAGE` in the Dockerfile), never rebuilt here: keep that tag
  equal to `DRIVERS_TAG`.
- Each estimator has its own bridge extrinsic (`ev_bridge.yaml` OpenVINS, `ev_bridge_fast_lio.yaml`
  FAST-LIO2), selected by `EV_BRIDGE_CONFIG` together with `ODOMETRY_TOPIC`. `ev_bridge_fast_lio.yaml`
  follows the MID-360's axes (+X away from the cable connector): re-measure it whenever the mount changes.
- `LIO_TAG` must be a mullet-lio image with all of its patches (sha-7b28b1b or later): earlier ones
  segfault on the real MID-360 (IMU gaps) or tilt the world (no gravity alignment).
- PX4 trusts vision through the `EKF2_EV*_NOISE` floors (FAST-LIO reports σ ≈ 3 mm): change them in a
  mullet-px4 profile, not here.
- `feat/meta` merges only after the field checklist in issue #4.
- `config/realsense/d435i.yaml` and `config/openvins/kalibr_imucam_chain.yaml` must
  agree on the infra resolution (848x480): the calibration is only valid at that size.

## Build & test

```bash
colcon build --packages-select mullet_localization   # C++20, -Wall -Wextra -Wpedantic: keep it warning-free
colcon test --packages-select mullet_localization && colcon test-result --verbose
```

The image is arm64 (CUDA base). On an x86 laptop, build against an amd64 stand-in base
(`osrf/ros:jazzy-*` plus px4_msgs release/1.17 in `/opt/ros2_base_ws` and
`/usr/local/share/mullet-ros/setup.bash`) with `--build-arg BASE_IMAGE=...`.

On the drone, `scripts/test-on-orin.sh` (re)starts the stack in `.env` and prints each topic's
rate. Ask before running anything on the drone: experiments run there in parallel.
