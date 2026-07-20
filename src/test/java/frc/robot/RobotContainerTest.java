package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.constants.OperatorConstants;
import frc.robot.subsystems.vision.VisionMeasurement;
import org.junit.jupiter.api.Test;

class RobotContainerTest {
  private static final double EPSILON = 1e-9;

  @Test
  void globalVisionFusionGateStaysClosedByDefault() {
    var cameraFusionEnabledMeasurement =
        new VisionMeasurement(
            "cv1-front", new Pose2d(), 1.0, VecBuilder.fill(0.1, 0.1, 0.1), 2, 2.0, -1.0, true, true);

    assertFalse(OperatorConstants.USE_VISION_POSE_FUSION);
    assertFalse(RobotContainer.shouldFuseVisionMeasurement(cameraFusionEnabledMeasurement));
  }

  @Test
  void dualControllerPortsAndOperatorAimRateMatchControlPlan() {
    assertEquals(2, OperatorConstants.DRIVER_CONTROLLER_PORT);
    assertEquals(3, OperatorConstants.OPERATOR_CONTROLLER_PORT);
    assertEquals(
        Math.toRadians(90.0),
        OperatorConstants.OPERATOR_AIM_MAX_ANGULAR_RATE_RADIANS_PER_SECOND,
        EPSILON);
  }

  @Test
  void driveControlPriorityMatchesTwoControllerPlan() {
    assertEquals(
        RobotContainer.DriveControlMode.DISABLED,
        RobotContainer.resolveDriveControlMode(false, true, true, true));
    assertEquals(
        RobotContainer.DriveControlMode.BRAKE,
        RobotContainer.resolveDriveControlMode(true, true, true, true));
    assertEquals(
        RobotContainer.DriveControlMode.OPERATOR_AIM,
        RobotContainer.resolveDriveControlMode(true, false, true, true));
    assertEquals(
        RobotContainer.DriveControlMode.DRIVER_HEADING_HOLD,
        RobotContainer.resolveDriveControlMode(true, false, false, true));
    assertEquals(
        RobotContainer.DriveControlMode.DRIVER,
        RobotContainer.resolveDriveControlMode(true, false, false, false));
  }

  @Test
  void axisScalingAppliesDeadbandSquareCurveAndRequestedLimit() {
    double aimLimit = OperatorConstants.OPERATOR_AIM_MAX_ANGULAR_RATE_RADIANS_PER_SECOND;

    assertEquals(0.0, RobotContainer.scaleAxis(0.0, aimLimit), EPSILON);
    assertEquals(0.0, RobotContainer.scaleAxis(0.07, aimLimit), EPSILON);
    assertEquals(aimLimit, RobotContainer.scaleAxis(1.0, aimLimit), EPSILON);
    assertEquals(-aimLimit, RobotContainer.scaleAxis(-1.0, aimLimit), EPSILON);

    double deadbandedHalfInput =
        (0.5 - OperatorConstants.JOYSTICK_DEADBAND)
            / (1.0 - OperatorConstants.JOYSTICK_DEADBAND);
    assertEquals(
        deadbandedHalfInput * deadbandedHalfInput * aimLimit,
        RobotContainer.scaleAxis(0.5, aimLimit),
        EPSILON);
  }

  @Test
  void driverEjectOverridesOperatorShootWithoutDependingOnAimTakeover() {
    assertFalse(RobotContainer.shouldRunShooter(false, false, true));
    assertFalse(RobotContainer.shouldRunShooter(true, true, true));
    assertFalse(RobotContainer.shouldRunShooter(true, false, false));
    assertTrue(RobotContainer.shouldRunShooter(true, false, true));
  }
}
