# Swerve PID Reference Notes

This project uses the CTRE Phoenix 6 generated swerve structure. Drive and steer PID values are
centralized in `generated/TunerConstants.java` and applied through `SwerveModuleConstantsFactory`.

## GitHub References Checked

- CTRE Phoenix6 examples:
  `CrossTheRoadElec/Phoenix6-Examples/java/SwerveWithPathPlanner/.../TunerConstants.java`
- Team 254 2025:
  `Team254/FRC-2025-Public/src/main/java/com/team254/frc2025/subsystems/drive/CompTunerConstants.java`
- Mechanical Advantage 6328 2025/2026:
  `Mechanical-Advantage/RobotCode2025Public` and `RobotCode2026Public` drive constants and module IO
- Code Orange 3476 offseason:
  `FRC3476/Godzilla-ReefScapeOffseason/src/main/java/frc/robot/subsystems/drive/CompTunerConstants.java`

## Useful Patterns

- CTRE, 254, and 3476 all keep steer and drive gains in shared drivetrain constants, not scattered
  per command.
- Common Phoenix 6 steer starting point is around `kP = 100`, `kD = 0.5`, with voltage output.
- Drive voltage closed-loop examples often start around `kP = 0.1`, `kV = 0.124`.
- 6328 explicitly keeps per-module absolute encoder offsets in constants and applies current limits
  before tuning.
- Real CANcoder offsets and inversion are more important than copying another team's PID numbers.

## Current Bringup Choices

- Active gear ratio, wheel radius, module geometry, CANcoder offsets, speed, and steer gains now
  follow `C:/Users/LunarExploration/Desktop/MSA2026FRC/refcode/FRC-9999`.
- Each motor now has its own named `Slot0Configs` in `generated/TunerConstants.java`:
  `LF_TURN_GAINS`, `LF_FB_GAINS`, `RF_TURN_GAINS`, `RF_FB_GAINS`, `LB_TURN_GAINS`,
  `LB_FB_GAINS`, `RB_TURN_GAINS`, and `RB_FB_GAINS`.
- Initial steer gains follow the validated reference: `kP = 100`, `kD = 0.5`, `kV = 3.21`.
- Initial drive voltage gains stay close to the CTRE generated reference.
- Drive outputs remain open-loop during joystick bringup.
- A right-trigger deadman gate is required before Teleop/Test drive requests are sent.
- Test mode uses robot-centric ultra-slow motion.

## Required Before Full-Speed Driving

1. Measure and enter all four CANcoder offsets.
2. Confirm steer motor inversion and CANcoder sensor direction for every module.
3. Confirm wheel radius, gear ratios, track width, and wheelbase.
4. Raise current limits and speed caps only after the modules hold angle without oscillation.
