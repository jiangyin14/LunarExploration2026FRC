# PhotonVision cv1-front v1 Handoff

## Verified Coprocessor State

- Coprocessor: `10.99.99.101`
- Hostname: `LunarExploration-CV1`
- PhotonVision version: `v2026.3.4`
- PhotonVision camera unique id: `418ecef6-1856-4df5-8608-96bf8d2aab6b`
- PhotonVision camera nickname: `cv1-front`
- Input stream: `http://10.99.99.101:1181/stream.mjpg`
- Processed stream: `http://10.99.99.101:1182/stream.mjpg`
- Calibrated resolution present: `640x480`
- AprilTag field layout: WPILib `2026-rebuilt-andymark`
- Field dimensions verified through PhotonVision websocket: `16.518m x 8.043m`

## CV2 Coprocessor State

- Coprocessor: `10.99.99.102`
- Hostname: `LunarExploration-CV2`
- PhotonVision version: `v2026.3.4`
- Static IP verified through PhotonVision network config: `10.99.99.102`
- Web UI: `http://10.99.99.102:5800/`
- AprilTag field layout: WPILib `2026-rebuilt-andymark`
- Field dimensions verified through PhotonVision websocket after upload: `16.518m x 8.043m`
- Configured cameras on CV2: `0`
- Robot code reserves `cv2-front-down` and `cv2-rear-down`, but both remain `enabled=false`.

## Pipeline 0

- Nickname: `AprilTag Front`
- Type: `AprilTag`
- `solvePNPEnabled`: `true`
- `doMultiTarget`: `true`
- `doSingleTargetAlways`: `true`
- Tag family: `kTag36h11`
- Target model: `kAprilTag6p5in_36h11`

## Robot Code Contract

- `VisionConstants.DEFAULT_FIELD_LAYOUT` is `REBUILT_ANDYMARK`.
- `VisionConstants.CAMERA_CONFIGS[0]` is `cv1-front` and is the only enabled v1 camera.
- `cv1-front.fusionEnabled` is `false` until the real `robotToCamera` transform is measured.
- `OperatorConstants.USE_VISION_SUBSYSTEM` is `true`.
- `OperatorConstants.USE_VISION_POSE_FUSION` is `false`.
- `RobotContainer.updateVisionFusion()` only fuses measurements when both the global fusion flag and the per-camera fusion flag are true.

## Driver Dashboard Signals

- Processed stream URL is published from `VisionConstants.CV1_FRONT_STREAM_URL`.
- CV1 PhotonVision URL is published from `VisionConstants.CV1_WEB_URL`.
- CV2 PhotonVision URL is published from `VisionConstants.CV2_WEB_URL`.
- Elastic shows NT4 connection state for both coprocessors:
  - `Elastic/Vision/CV1/NT4Connected`
  - `Elastic/Vision/CV2/NT4Connected`
  - `Elastic/Vision/AllCoprocessorsNT4Connected`
- Diagnostics also publishes each coprocessor's observed NT4 remote id and remote IP.
- SmartDashboard keys use the `Vision/cv1-front/...` prefix.
- Useful bring-up keys:
  - `Vision/cv1-front/Connected`
  - `Vision/cv1-front/HasPose`
  - `Vision/cv1-front/PoseSource`
  - `Vision/cv1-front/TagCount`
  - `Vision/cv1-front/AvgDistanceMeters`
  - `Vision/cv1-front/Ambiguity`
  - `Vision/cv1-front/LatencyMs`
  - `Vision/cv1-front/FPS`
  - `Vision/cv1-front/LastEstimateAccepted`
  - `Vision/cv1-front/CandidatePose/XMeters`
  - `Vision/cv1-front/CandidatePose/YMeters`
  - `Vision/cv1-front/CandidatePose/ZMeters`
  - `Vision/cv1-front/CandidatePose/YawDeg`

## Fusion Enable Checklist

1. Measure the real front camera `robotToCamera` transform on the robot.
2. Update the `CV1_FRONT` transform in `VisionConstants`.
3. Set `cv1-front.fusionEnabled` to `true`.
4. Set `OperatorConstants.USE_VISION_POSE_FUSION` to `true`.
5. Verify a stationary robot pose does not jump when AprilTags enter view.
6. Push the robot slowly and confirm odometry and vision converge without oscillation.
