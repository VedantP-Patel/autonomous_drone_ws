# ADR-001: Dual-Monocular + Barometer + IMU Architecture (Zero LiDAR / Zero Depth Camera)

- **Status:** Accepted
- **Date:** 2026-12-14

## Context
Target flight hardware is weight- and cost-constrained (`Raspberry Pi 4B/5`, `Pixhawk 6C Mini`, forward RGB camera without stereo/ToF depth, downward optical-flow camera, barometer/rangefinder). Full 3D LiDAR or RealSense depth sensors exceed payload and USB bandwidth budgets.

## Decision
1. Use a **forward monocular camera** feeding two parallel estimators:
   - `IDetector` (`YOLO11n ONNX` / `FloorSeam` / `GazeboColor`) + `MonoScanBuilder` (Inverse Perspective Mapping floor-contact rays + optional monocular depth NN).
   - `FrontFlowNode` (320x240 sparse Lucas-Kanade optical flow Time-To-Collision & left/right expansion balance for untextured walls).
2. Fuse `/mono_scan` and `/flow_mono_scan` into an indoor log-odds `LogOddsGrid` (`/occupancy_grid`) with 2D Euclidean distance transform (`cv::distanceTransform`).
3. Use a **downward monocular camera** (`DownwardVisionNode`) scaled by barometer altitude + ArUco marker ID=0 detection for GPS-denied velocity odometry and precision landing.

## Consequences
- Zero external LiDAR or depth camera required.
- Requires monocular floor-horizon calibration (`camera_pitch_deg`) and careful false-positive rejection (sky/wall-interior exclusion) enforced via `IDetector` plugins and GTests.
