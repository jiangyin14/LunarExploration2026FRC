# CV1 Auto-Aim Calibration

## Measurement convention

- Robot disabled and stationary.
- Shooter centerline aimed at the physical scoring opening center, not at an AprilTag.
- Distance measured horizontally from the shooter exit center to the scoring structure plane.
- Camera name: `cv1-front`
- Resolution: `320x240` at `30 FPS`
- Active processed stream: `http://10.99.99.101:1182/stream.mjpg`

## Alignment samples

| Distance (m) | Fiducial ID | Samples | Pitch mean (deg) | Yaw mean (deg) | Skew mean (deg) | Area mean (%) | Yaw range (deg) | Area range (%) |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 2.00 | 19 | 20 | -9.5270 | -15.5365 | 0.0000 | 1.3515 | -15.54 to -15.53 | 1.35 to 1.38 |

The non-zero yaw is intentional. It is the observed fiducial bearing while the shooter,
not the offset camera or tag, is aligned with the scoring opening center.
